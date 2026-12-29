import json
p=r"D:\视觉仓储\xunjing\slam-research\euroc_eval\results\vins_fusion\run_meta.json"
m=json.load(open(p,encoding="utf-8"))
m["shutdown_abort"]=True
m["node_exit_code"]=134
m["shutdown_note"]="After bag playback (exit 0) and pose drain, vins_node was stopped with SIGINT; it aborted with 'terminate called without an active exception' (exit 134). Upstream rosNodeTest.cpp never joins its sync_thread, so std::thread destructor calls std::terminate at shutdown. All 1831 pose lines were already written/flushed (last pose timestamp 1403636763813555456 == last cam0 frame timestamp), so the saved trajectory is complete; the abort is a shutdown-only bug. vio.csv last line matches last cam0 frame."
m["status"]="completed"
json.dump(m,open(p,"w",encoding="utf-8"),indent=2,ensure_ascii=False)
print(json.dumps({k:m[k] for k in ["wall_seconds","bag_play_seconds","poses_written","node_exit_code","shutdown_abort","status"]},indent=1))
