# このファイルはCM4上の制御用Web APIを担当し、制御プロセスとカメラサーバーを起動・停止する。
# このファイルは CM4 上の制御用 Web API を担当する。
# 制御ブリッジ、feedback 転送、カメラサーバーの起動停止をまとめて行う。
from fastapi import FastAPI, HTTPException
import subprocess
import uvicorn
import socket
import fcntl
import struct
import os

app = FastAPI()

network_interface = os.environ.get("ORION_CM4_NETWORK_INTERFACE") or "wlan0"


def get_ip_address(ifname=network_interface):
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    return socket.inet_ntoa(
        fcntl.ioctl(
            s.fileno(),
            0x8915,  # SIOCGIFADDR
            struct.pack('256s', ifname[:15].encode('utf-8'))
        )[20:24]
    )

@app.post("/start")
def start_control():
    status = get_status()
    if status["running"]:
        print("already_running")
        return {"status": "already_running"}
    
    base_dir = os.path.dirname(os.path.abspath(__file__))
    bin_dir = os.path.join(base_dir, "bin")
    ip = get_ip_address()
    ip_last = ip.split(".")[-1]

    executable_path = os.path.join(bin_dir, "ai_cmd_v2.out")
    command = [executable_path, "-s", "1000000"]
    robot_id = int(ip_last) - 100
    expected = os.environ.get("ORION_MACHINE_NO")
    if expected is not None and str(robot_id) != expected:
        raise HTTPException(503, "Device number differs from the configured machine")
    if not ip.startswith("192.168.20.") or not 0 <= robot_id <= 10:
        raise HTTPException(503, "The selected network interface has no Orion machine IP")
    command.extend(["--robot-id", str(robot_id)])
    serial_port = os.environ.get("ORION_CM4_SERIAL_PORT")
    if serial_port:
        command.extend(["--serial-port", serial_port])
    # 経路追従は既定で無効。ORION_CM4_PATH_FOLLOW=1 の機体だけ有効にする。
    if os.environ.get("ORION_CM4_PATH_FOLLOW") == "1":
        command.append("--path-follow")
    # 速度指令から位置に反映されるまでの遅れの補償 [ms]。未設定・0 で無効。
    latency_comp_ms = os.environ.get("ORION_CM4_LATENCY_COMP_MS")
    if latency_comp_ms:
        command.extend(["--latency-comp-ms", latency_comp_ms])
    # 経路追従中の直交方向の遅れ [ms] と P ゲイン。未設定は経路方向と同じ。
    latency_comp_cross_ms = os.environ.get("ORION_CM4_LATENCY_COMP_CROSS_MS")
    if latency_comp_cross_ms:
        command.extend(["--latency-comp-cross-ms", latency_comp_cross_ms])
    latency_comp_body_ms = os.environ.get("ORION_CM4_LATENCY_COMP_BODY_MS")
    if latency_comp_body_ms:
        command.extend(["--latency-comp-body-ms", latency_comp_body_ms])
    body_accel_limit = os.environ.get("ORION_CM4_BODY_ACCEL_LIMIT")
    if body_accel_limit:
        command.extend(["--body-accel-limit", body_accel_limit])
    body_map = os.environ.get("ORION_CM4_BODY_MAP")
    if body_map:
        command.extend(["--body-map", body_map])
    # 経路追従で、通過してよい頂点の速度の上限を tolerance の円に入る時点で満たすよう制動する。ORION_CM4_PATH_CORNER_BRAKE=1 のときだけ。
    if os.environ.get("ORION_CM4_PATH_CORNER_BRAKE") == "1":
        command.append("--path-corner-brake")
    # 経路追従の制動曲線に入れる応答の遅れ [ms]。未設定なら無効。
    path_brake_lag_ms = os.environ.get("ORION_CM4_PATH_BRAKE_LAG_MS")
    if path_brake_lag_ms:
        command.extend(["--path-brake-lag-ms", path_brake_lag_ms])
    # 経路追従の射影と制動にも機体座標の遅延補償を使う。ORION_CM4_PATH_PREDICT_BODY=1 のときだけ。
    if os.environ.get("ORION_CM4_PATH_PREDICT_BODY") == "1":
        command.append("--path-predict-body")
    kp_cross = os.environ.get("ORION_CM4_KP_CROSS")
    if kp_cross:
        command.extend(["--kp-cross", kp_cross])
    subprocess.Popen(command)

    executable_path = os.path.join(bin_dir, "robot_feedback.out")
    subprocess.Popen([executable_path,"-s","1000000","-n",ip_last])

    executable_path = os.path.join(base_dir, "camera", "dist", "cam_server_v3")
    hsv_config_path = os.path.join(base_dir, "runtime", "cam_server_v3_hsv.json")
    env = os.environ.copy()
    env["ORION_CM4_HSV_CONFIG"] = hsv_config_path
    subprocess.Popen([executable_path, "-n", ip_last, "--mcast-if", network_interface], env=env)

    return {"status": "started"}

@app.post("/stop")
def stop_control():
    subprocess.run(["pkill", "-f", "ai_cmd_v2.out"])
    subprocess.run(["pkill", "-f", "robot_feedback.out"])
    subprocess.run(["pkill", "-f", "cam_server_v3"])
    return {"status": "stopped"}

@app.get("/status")
def get_status():
    result = subprocess.run(["pgrep", "-f", "ai_cmd_v2.out"], capture_output=True)
    return {"running": result.returncode  == 0}

if __name__ == "__main__":
    ip = get_ip_address()
    print(ip)
    uvicorn.run(app, host=ip, port=8000)
