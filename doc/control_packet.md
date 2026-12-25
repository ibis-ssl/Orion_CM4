# 制御通信の参照先

AI・CM4・Main間で共有する定義はspecsを参照する。

- [制御パケット・符号化・CHECK_COUNTER](../specs/common/control_packet.md)
- [位置制御設定パケット](../specs/common/config_packet.md)
- [走行制御の分担](../specs/common/motion_control.md) / [走行制御の拡張パケット](../specs/common/motion_control_packets.md)
- [機体番号とネットワーク](../specs/common/system_overview.md#機体番号とネットワーク)
- [停止判定と各層の責務](../specs/common/safety_stop.md)
- [拡張モードの配置](../specs/common/control_modes.md) / [AtlasのSPI2](../specs/common/atlas_spi.md) / [ボール基準制御の検討事項](../specs/proposals/control_modes.md)

このrepo内の実装は[ブリッジ](bridge.md)、[位置制御](position_control.md)、[シミュレータ](simulation.md)を参照する。
