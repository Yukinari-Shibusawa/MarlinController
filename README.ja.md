# MarlinController

[English](README.md) | **日本語**

[![CI](https://github.com/Yukinari-Shibusawa/MarlinController/actions/workflows/ci.yml/badge.svg)](https://github.com/Yukinari-Shibusawa/MarlinController/actions/workflows/ci.yml) [![License: MIT](https://img.shields.io/badge/License-MIT-blue.svg)](LICENSE) ![C++17](https://img.shields.io/badge/C%2B%2B-17-00599C.svg)

## デモ

[![デモ: 3Dプリンター転用自動給水機](https://img.youtube.com/vi/6bAElQh5MVo/hqdefault.jpg)](https://www.youtube.com/watch?v=6bAElQh5MVo)

MachineCoordinator・ArduinoController・MarlinController・EasyMachineLanguageで制作した、3Dプリンター転用の自動給水機の試作です（[YouTubeで見る](https://www.youtube.com/watch?v=6bAElQh5MVo)）。

## 概要

C++17で実装した汎用モーションコントローラーライブラリと、Marlinと対話する実験用CLIです。
公開APIは特定用途に依存せず、通信層を差し替えられる構成です。現在の実通信実装は
LinuxのUSBシリアル経由でMarlin G-codeを送信します。

## 主な機能

- XYZ単軸移動、複数軸補間、XY/XZ全円弧の位置・移動制限を管理する`motion::MotionController`
- 通信方式の抽象インターフェース`MotionTransport`とMarlin実装
- 位置・距離はmm、送り速度はmm/minで扱う公開API
- モック通信・疑似端末を使い、実機を動かさないテスト

## 必要環境

- CMake 3.16以降
- C++17対応コンパイラ
- Linux環境（USBシリアルのMarlin通信を利用する場合）

## ビルドとテスト

```sh
make build
make test
```

## クイックスタート

CLIを起動する場合は、使用するシリアルポートを明示します。

```sh
./build/MarlinController --port /dev/ttyUSB0
```

ライブラリAPIの組み込み例、位置原点の扱い、移動制限、実機を安全に操作する手順は
利用ガイドを参照してください。ライブラリの`move`/`moveTo`は実機を動かします。

## 詳細ドキュメント

- [利用ガイド](docs/USAGE.md) — API、設定、CLI、実機操作と安全上の注意
- [開発ガイド](docs/DEVELOPMENT.md) — 構成、テスト、変更手順、手動受け入れ試験

## 関連プロジェクト

以下のライブラリは単独でも、組み合わせても使えます。

| リポジトリ | 役割 |
|---|---|
| [ArduinoController](https://github.com/Yukinari-Shibusawa/ArduinoController) | USBシリアル経由のArduino Uno GPIO出力（デジタル・PWM・サーボ） |
| **MarlinController** （このリポジトリ） | MarlinファームウェアのG-codeによるXYZ移動 |
| [BeltConveyorController](https://github.com/Yukinari-Shibusawa/BeltConveyorController) | ベルトコンベアの登録と動作シーケンス |
| [EasyMachineLanguage](https://github.com/Yukinari-Shibusawa/EasyMachineLanguage) | 機械プログラム用のFOR/IF制御言語 |
| [MachineCoordinator](https://github.com/Yukinari-Shibusawa/MachineCoordinator) | 上記ライブラリを組み合わせて1台の機械として動かす |

## ライセンスと免責事項

[MIT License](LICENSE)で公開しています。コピー、改変、再配布、商用利用は自由です。

本ソフトウェアは現状有姿（AS IS）で提供され、動作・安全性・特定目的への適合性を含め、
いかなる保証もありません。利用は**すべて利用者自身の責任**で行ってください。
作者は、本ソフトウェアの利用または利用不能によって生じたいかなる損害（機器の破損、
けが、火災、データの損失、第三者への損害などを含む）についても責任を負いません。

モーターやポンプなどの実機を動かす場合は、可動範囲、配線、電源、非常停止を利用者自身で確認し、
人や物に危害が及ばない環境で、低速・小さな動作から試してください。
