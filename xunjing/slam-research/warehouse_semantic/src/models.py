"""Lightweight segmentation models for warehouse semantic fine-tuning (PyTorch, CPU-friendly).

UNetSmall: compact U-Net from scratch (no external weights) — ONNX/OpenCV DNN friendly ops only:
  Conv3x3, BatchNorm, ReLU, MaxPool2d, Upsample(bilinear), Concat, Conv1x1, Softmax (in SegNet wrapper).
MobileNetUNet: torchvision MobileNetV3-Large (optional ImageNet pretrained) encoder + light decoder.
"""
import torch
import torch.nn as nn
import torch.nn.functional as F


def conv_bn_relu(ic, oc, k=3):
    return nn.Sequential(
        nn.Conv2d(ic, oc, k, padding=k // 2, bias=False),
        nn.BatchNorm2d(oc), nn.ReLU(inplace=True),
        nn.Conv2d(oc, oc, k, padding=k // 2, bias=False),
        nn.BatchNorm2d(oc), nn.ReLU(inplace=True),
    )


class UNetSmall(nn.Module):
    def __init__(self, num_classes=7, base=24):
        super().__init__()
        b = base
        self.e1 = conv_bn_relu(3, b)
        self.e2 = conv_bn_relu(b, b * 2)
        self.e3 = conv_bn_relu(b * 2, b * 4)
        self.e4 = conv_bn_relu(b * 4, b * 8)
        self.bott = conv_bn_relu(b * 8, b * 8)
        self.up3 = nn.Conv2d(b * 8, b * 8, 1)
        self.d3 = conv_bn_relu(b * 8 + b * 8, b * 8)
        self.up2 = nn.Conv2d(b * 8, b * 4, 1)
        self.d2 = conv_bn_relu(b * 4 + b * 4, b * 4)
        self.up1 = nn.Conv2d(b * 4, b * 2, 1)
        self.d1 = conv_bn_relu(b * 2 + b * 2, b * 2)
        self.up0 = nn.Conv2d(b * 2, b, 1)
        self.d0 = conv_bn_relu(b + b, b)
        self.head = nn.Conv2d(b, num_classes, 1)

    def forward(self, x):
        e1 = self.e1(x)
        e2 = self.e2(F.max_pool2d(e1, 2))
        e3 = self.e3(F.max_pool2d(e2, 2))
        e4 = self.e4(F.max_pool2d(e3, 2))
        bt = self.bott(F.max_pool2d(e4, 2))
        u = F.interpolate(self.up3(bt), size=e4.shape[-2:], mode="bilinear", align_corners=False)
        d3 = self.d3(torch.cat([u, e4], 1))
        u = F.interpolate(self.up2(d3), size=e3.shape[-2:], mode="bilinear", align_corners=False)
        d2 = self.d2(torch.cat([u, e3], 1))
        u = F.interpolate(self.up1(d2), size=e2.shape[-2:], mode="bilinear", align_corners=False)
        d1 = self.d1(torch.cat([u, e2], 1))
        u = F.interpolate(self.up0(d1), size=e1.shape[-2:], mode="bilinear", align_corners=False)
        d0 = self.d0(torch.cat([u, e1], 1))
        return self.head(d0)


class MobileNetUNet(nn.Module):
    """MobileNetV3-Large feature encoder (stride 2/4/8/16/32) + UNet-ish decoder. Optional ImageNet weights."""
    def __init__(self, num_classes=7, pretrained=True):
        super().__init__()
        import torchvision
        backbone = torchvision.models.mobilenet_v3_large(weights="DEFAULT" if pretrained else None)
        f = backbone.features
        # feature indices for MobileNetV3-Large: 0..1 stride2(16); 2..3 stride4(24); 4..6 stride8(40); 7..12 stride16(112); 13..16 stride32(960)
        self.stem = f[0:2]      # /2 16
        self.s2 = f[2:4]        # /4 24
        self.s3 = f[4:7]        # /8 40
        self.s4 = f[7:13]       # /16 112
        self.s5 = f[13:17]      # /32 960
        self.up4 = nn.Conv2d(960, 112, 1); self.d4 = conv_bn_relu(224, 112)
        self.up3 = nn.Conv2d(112, 40, 1); self.d3 = conv_bn_relu(80, 40)
        self.up2 = nn.Conv2d(40, 24, 1); self.d2 = conv_bn_relu(48, 24)
        self.up1 = nn.Conv2d(24, 16, 1); self.d1 = conv_bn_relu(32, 16)
        self.up0 = nn.Conv2d(16, 16, 1); self.d0 = conv_bn_relu(32, 16)
        self.head = nn.Conv2d(16, num_classes, 1)

    def forward(self, x):
        s1 = self.stem(x); s2 = self.s2(s1); s3 = self.s3(s2); s4 = self.s4(s3); s5 = self.s5(s4)
        u = F.interpolate(self.up4(s5), size=s4.shape[-2:], mode="bilinear", align_corners=False); d4 = self.d4(torch.cat([u, s4], 1))
        u = F.interpolate(self.up3(d4), size=s3.shape[-2:], mode="bilinear", align_corners=False); d3 = self.d3(torch.cat([u, s3], 1))
        u = F.interpolate(self.up2(d3), size=s2.shape[-2:], mode="bilinear", align_corners=False); d2 = self.d2(torch.cat([u, s2], 1))
        u = F.interpolate(self.up1(d2), size=s1.shape[-2:], mode="bilinear", align_corners=False); d1 = self.d1(torch.cat([u, s1], 1))
        u = F.interpolate(self.up0(d1), size=x.shape[-2:], mode="bilinear", align_corners=False); d0 = self.d0(torch.cat([u, x], 1))
        return self.head(d0)


class SegProbWrapper(nn.Module):
    """Export wrapper: returns softmax probabilities [N,C,H,W] for direct app argmax."""
    def __init__(self, net):
        super().__init__()
        self.net = net

    def forward(self, x):
        return torch.softmax(self.net(x), dim=1)


def build_model(arch="unet", num_classes=7, base=24, pretrained=False):
    if arch == "unet":
        return UNetSmall(num_classes=num_classes, base=base)
    if arch == "mobunet":
        return MobileNetUNet(num_classes=num_classes, pretrained=pretrained)
    raise ValueError(arch)
