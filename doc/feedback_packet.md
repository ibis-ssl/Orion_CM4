# フィードバック通信の参照先

Main・CM4・PCで共有する128バイト配置、同期値、CRC、単位の正本は[specsのフィードバックパケット](../specs/common/feedback_packet.md)に置く。

CM4でのUART受信・検証・loopback転送と非走行確認は[ブリッジ実装](bridge.md)、PCでの復号と表示は[ホストツール](host_tools.md)を参照する。
