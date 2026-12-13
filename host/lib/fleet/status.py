# このファイルは稼働状態(running/stopped/offline)とデプロイ済み commit を
# マージしたフリートステータスを提供する。
from concurrent.futures import ThreadPoolExecutor, as_completed

from host.lib.cm4_control_client import fetch_status
from host.lib.fleet import ssh
from host.lib.fleet.deploy import check_device, service_state, read_deployed_commit


def _fetch_one(host, password=None):
    state = "Offline"
    commit = None
    try:
        client = ssh.connect(host, allow_unknown_host=False, timeout=5.0, password=password)
        try:
            commit = read_deployed_commit(client, host)
            state = service_state(client, host, check_device(client, host))
        finally:
            client.close()
    except ValueError:
        state = 'Unregistered/Mismatch'
    except Exception:
        if host.profile == "orion-cm4":
            state = fetch_status(host.ip, host.control_port)["state"]
        commit = None

    return {
        "machine_no": host.machine_no,
        "ip": host.ip,
        "state": state,
        "profile": host.profile,
        "commit": commit,
    }


def fleet_status(hosts, max_workers=8, password=None):
    if password is not None and len(hosts) != 1:
        raise ValueError("パスワード指定は1台ずつ行ってください")
    results = []
    with ThreadPoolExecutor(max_workers=max_workers) as executor:
        futures = [executor.submit(_fetch_one, host, password) for host in hosts]
        for future in as_completed(futures):
            results.append(future.result())
    return sorted(results, key=lambda r: r["ip"])
