# MarlinController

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
