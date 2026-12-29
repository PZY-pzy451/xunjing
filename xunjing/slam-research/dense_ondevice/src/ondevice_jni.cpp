// JNI entry points for libdense_ondevice.so (task-29 / v5).
// Exact Java class expected:
//   package com.xunjing.slam;
//   public final class OnDeviceDense {
//     static { System.loadLibrary("dense_ondevice"); }
//     public static native String nativeReconstruct(String modelPath, String datasetDir,
//                                                   String outDir, int maxDim);
//     public static native String nativeVersion();
//   }
// Both methods are synchronous; call nativeReconstruct on a background thread.

#include <jni.h>

#include <exception>
#include <string>

#include "dense_ondevice_core.hpp"

namespace {
std::string toStd(JNIEnv* env, jstring js) {
  if (js == nullptr) return std::string();
  const char* p = env->GetStringUTFChars(js, nullptr);
  if (p == nullptr) return std::string();
  std::string s(p);
  env->ReleaseStringUTFChars(js, p);
  return s;
}
std::string esc(const std::string& s) {
  std::string o;
  for (unsigned char c : s) {
    switch (c) {
      case '"': o += "\\\""; break;
      case '\\': o += "\\\\"; break;
      case '\n': o += "\\n"; break;
      case '\r': o += "\\r"; break;
      case '\t': o += "\\t"; break;
      default:
        if (c < 0x20) { char b[8]; std::snprintf(b, sizeof(b), "\\u%04x", c); o += b; }
        else o.push_back(static_cast<char>(c));
    }
  }
  return o;
}
std::string resultJson(const xunjing::dense_ondevice::Result& r) {
  if (!r.ok) {
    return "{\"ok\":false,\"error\":\"" + esc(r.error) + "\",\"ms\":" + std::to_string(r.total_ms) +
           ",\"keyframes\":" + std::to_string(r.keyframes) + ",\"used_frames\":" + std::to_string(r.used_frames) +
           ",\"stage\":\"error\",\"version\":\"" + esc(xunjing::dense_ondevice::versionString()) + "\"}";
  }
  std::string s = "{\"ok\":true,\"ms\":" + std::to_string(r.total_ms) +
                  ",\"depth_ms\":" + std::to_string(r.depth_ms) +
                  ",\"align_ms\":" + std::to_string(r.align_ms) +
                  ",\"tsdf_ms\":" + std::to_string(r.tsdf_ms) +
                  ",\"mc_ms\":" + std::to_string(r.mc_ms) +
                  ",\"export_ms\":" + std::to_string(r.export_ms) +
                  ",\"keyframes\":" + std::to_string(r.keyframes) +
                  ",\"used_frames\":" + std::to_string(r.used_frames) +
                  ",\"vertices\":" + std::to_string(r.vertices) +
                  ",\"triangles\":" + std::to_string(r.triangles) +
                  ",\"points\":" + std::to_string(r.points) +
                  ",\"output_dir\":\"" + esc(r.output_dir) + "\"" +
                  ",\"id\":\"" + esc(r.id) + "\",\"error\":\"\"" +
                  ",\"voxel_size_units\":" + std::to_string(r.voxel_size) +
                  ",\"grid\":{\"nx\":" + std::to_string(r.grid_nx) + ",\"ny\":" + std::to_string(r.grid_ny) +
                  ",\"nz\":" + std::to_string(r.grid_nz) + "}" +
                  ",\"stage\":\"done\",\"ondevice\":true,\"depth_model\":\"MiDaS v2.1 small 256\"" +
                  ",\"version\":\"" + esc(xunjing::dense_ondevice::versionString()) + "\"}";
  return s;
}
}  // namespace

extern "C" {

JNIEXPORT jstring JNICALL Java_com_xunjing_slam_OnDeviceDense_nativeVersion(JNIEnv* env, jclass) {
  return env->NewStringUTF(xunjing::dense_ondevice::versionString());
}

JNIEXPORT jstring JNICALL Java_com_xunjing_slam_OnDeviceDense_nativeReconstruct(
    JNIEnv* env, jclass, jstring modelPath, jstring datasetDir, jstring outDir, jint maxDim) {
  using namespace xunjing::dense_ondevice;
  Result r;
  try {
    const std::string model = toStd(env, modelPath);
    const std::string dataset = toStd(env, datasetDir);
    std::string out = toStd(env, outDir);
    if (out.empty()) {
      r.ok = false;
      r.error = "outDir is empty";
    } else {
      Options o;
      o.max_dim = static_cast<int>(maxDim);
      o.preview = false;
      o.write_obj = false;
      r = reconstruct(model, dataset, out, o);
    }
  } catch (const std::exception& e) {
    r.ok = false;
    r.error = std::string("native exception: ") + e.what();
  } catch (...) {
    r.ok = false;
    r.error = "native exception: unknown";
  }
  return env->NewStringUTF(resultJson(r).c_str());
}

}  // extern "C"
