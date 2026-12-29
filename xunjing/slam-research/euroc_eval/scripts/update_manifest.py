import json,os
root=r"D:\视觉仓储\xunjing\slam-research\datasets\Euroc"
p=os.path.join(root,"MH_01_easy.fetch_manifest.json")
m=json.load(open(p,encoding="utf-8"))
mav0=os.path.join(root,"MH_01_easy","mav0")
m["counts"]={
 "cam0/data_png":len([x for x in os.listdir(os.path.join(mav0,"cam0","data")) if x.endswith(".png")]),
 "cam1/data_png":len([x for x in os.listdir(os.path.join(mav0,"cam1","data")) if x.endswith(".png")]),
 "imu0_csv_rows":sum(1 for _ in open(os.path.join(mav0,"imu0","data.csv"),encoding="utf-8",errors="replace"))-1,
 "state_groundtruth_estimate0_csv_rows":sum(1 for _ in open(os.path.join(mav0,"state_groundtruth_estimate0","data.csv"),encoding="utf-8",errors="replace"))-1,
 "mav0_entries":sorted(os.listdir(mav0)),
}
m["layout"]="datasets/Euroc/MH_01_easy/mav0 (ASL mav0 normalized from inner zip root)"
m["integrity"]={"outer_entry_crc32":m["entry_crc32"],"inflate_crc32_verified":"a1c54dd7","inflate_bytes_verified":m["entry_usize"],"inner_zip_sha256":m["inner_zip_sha256"],"inner_zip_testzip":"OK","note":"zlib raw-inflate CRC and size matched outer central-directory values; zipfile.testzip None"}
m["provenance_notes"]=[
 "Official ASL host robotics.ethz.ch timed out from this network (see logs/network_probe.txt / report); used third-party HuggingFace mirror GlowBond/EuRoC_MAV_Dataset machine_hall.zip via HTTP Range; only the MH_01_easy.zip entry was fetched.",
 "First download attempt was corrupted by Windows text-mode os.open/os.write (LF->CRLF); no artifact from that attempt was kept. Fixed with os.O_BINARY; second attempt verified by CRC32/SHA256/testzip."
]
json.dump(m,open(p,"w",encoding="utf-8"),indent=2,ensure_ascii=False)
print(json.dumps(m["counts"],indent=2)); print(m["inner_zip_sha256"])
