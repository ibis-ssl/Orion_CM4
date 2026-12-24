#!/usr/bin/env python3
"""Wi-Fi につながっている間の定期スキャンを止める。

NetworkManager は wpa_supplicant に接続先を登録するとき、定期スキャン (bgscan) を必ず付ける。スキャンの約 3 秒間は
チャンネルを巡回して指令が約 130 ms ずつ途切れ、機体が細かく止まる。登録された直後、接続が完了する前に
bgscan だけを空にする。接続が切れたときのスキャンと再接続は、NetworkManager と wpa_supplicant がこれまでどおり行う。
"""

import sys

from gi.repository import Gio, GLib

SERVICE = "fi.w1.wpa_supplicant1"
INTERFACE = SERVICE + ".Interface"
NETWORK = SERVICE + ".Network"


def disable_bgscan(bus, path):
    value = GLib.Variant("(ssv)", (NETWORK, "Properties", GLib.Variant("a{sv}", {"bgscan": GLib.Variant("s", "")})))
    try:
        bus.call_sync(SERVICE, path, "org.freedesktop.DBus.Properties", "Set", value, None, Gio.DBusCallFlags.NONE, 2000, None)
        print(f"定期スキャンを止めました: {path}", flush=True)
    except GLib.Error as error:
        print(f"定期スキャンを止められませんでした: {path}: {error.message}", file=sys.stderr, flush=True)


def registered_networks(bus):
    """すでに登録されている接続先。OS の起動時に登録のほうが先だった場合に備える。"""
    def get(path, interface, name):
        reply = bus.call_sync(SERVICE, path, "org.freedesktop.DBus.Properties", "Get", GLib.Variant("(ss)", (interface, name)),
                              None, Gio.DBusCallFlags.NO_AUTO_START, 2000, None)
        return reply.unpack()[0]

    try:
        return [network for interface in get("/fi/w1/wpa_supplicant1", SERVICE, "Interfaces")
                for network in get(interface, INTERFACE, "Networks")]
    except GLib.Error:
        return []  # wpa_supplicant がまだ動いていない


def main():
    bus = Gio.bus_get_sync(Gio.BusType.SYSTEM, None)
    bus.signal_subscribe(SERVICE, INTERFACE, "NetworkAdded", None, None, Gio.DBusSignalFlags.NONE,
                         lambda _bus, _sender, _path, _iface, _signal, args: disable_bgscan(bus, args.unpack()[0]))
    print("接続先の登録を待っています", flush=True)
    for path in registered_networks(bus):
        disable_bgscan(bus, path)
    GLib.MainLoop().run()


if __name__ == "__main__":
    main()
