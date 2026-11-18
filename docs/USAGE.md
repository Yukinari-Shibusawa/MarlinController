# ライブラリ利用者ガイド

この資料は、別の C++ プログラムから MarlinController プロジェクトが提供するライブラリを使う開発者向けです。公開 API クラスは `motion::MotionController` です。クラスの役割と各 API の契約は公開ヘッダーのコメントにも記載しています。

## 1. ビルドと組み込み

### 開発ツリーから利用する

利用側の CMake プロジェクトに MarlinController を追加し、アプリケーションからライブラリターゲットへリンクします。

```cmake
add_subdirectory(/path/to/MarlinController marlincontroller-build)

add_executable(my_app main.cpp)
target_link_libraries(my_app PRIVATE marlincontroller)
```

利用側のソースでは公開ヘッダーをインクルードします。

```cpp
#include <MarlinTransport.hpp>
#include <MotionController.hpp>
```

### インストールして利用する

```bash
cmake -S /path/to/MarlinController -B /path/to/MarlinController/build
cmake --build /path/to/MarlinController/build
cmake --install /path/to/MarlinController/build --prefix "$HOME/.local"
```

インストールされたヘッダーは `$HOME/.local/include`、静的ライブラリは `$HOME/.local/lib/libmarlincontroller.a` に配置されます。利用側ではこの include / library パスを指定し、`marlincontroller` をリンクしてください。現状は CMake package config をインストールしないため、`find_package(MarlinController)` は提供していません。

## 2. 最小の接続・位置取得例

次の例は接続し、ファームウェア情報と Marlin が推定する位置を読むところまでです。モーターを移動しません。

```cpp
#include <MarlinTransport.hpp>
#include <MotionController.hpp>

#include <chrono>
#include <iostream>
#include <memory>

int main() {
    const motion::MotionLimits limits{
        {200.0, 200.0, 180.0},       // X/Y/Z の上限座標 (mm): 実機に合わせる
        1.0,                         // 1 回の最大移動距離 (mm)
        60.0,                        // 最大要求送り速度 (mm/min)
        std::chrono::seconds(5),     // 最大移動時間
        std::chrono::seconds(10)     // 通信 timeout。最大移動時間以上にする
    };

    motion::MotionController controller(
        std::make_unique<motion::MarlinTransport>("/dev/ttyUSB0", 115200),
        limits);

    controller.connect();
    std::cout << controller.firmwareInfo() << '\n';

    const motion::Position estimated = controller.position();
    std::cout << "Firmware estimate: X=" << estimated.x
              << " Y=" << estimated.y
              << " Z=" << estimated.z << " mm\n";
    controller.disconnect();
}
```

`position()` が返すのはファームウェアのステップ計算上の位置です。物理原点や実際の位置が確認できたことにはなりません。初期状態では `isPositionKnown()` は `false` です。

物理的に原点復帰し、Marlinの座標系が信頼できると確認した場合は、
`synchronizePositionFromFirmware()`でファームウェアの現在位置をホスト側へ採用できます。
このAPIはG-codeを送信せず、座標系も変更しません。原点復帰前に呼ぶと、未知・未確定の位置を
既知として扱うことになるため、移動前の確認を必ず行ってください。

```cpp
const motion::Position current = controller.synchronizePositionFromFirmware();
// ホスト側の位置追跡が既知状態になる。物理原点復帰の代わりにはならない。
```

## 3. 原点を設定して相対移動する

`setCurrentPosition` は物理軸を原点へ動かしません。**利用者が安全な方法で機械を原点に合わせた後**、ソフトウェア座標を設定する操作です。下の `move` を呼ぶと実際のモーターが動きます。

```cpp
// 事前に物理軸を X=0 の原点へ合わせ、安全な状態を確認しておく。
controller.setCurrentPosition({0.0, 0.0, 0.0});

// X を +1 mm、要求上 1 秒相当の送り速度 (平均 60 mm/min = 1 mm/s) で動かす。
// 呼び出しは同期的で、Marlin の M400 完了後に戻る。
controller.move(motion::Axis::X, +1.0, std::chrono::seconds(1));

if (!controller.isPositionKnown()) {
    // 通信・応答異常後は位置を信用せず、再原点設定するまで動かさない。
}
```

`duration` は送り速度 `abs(distanceMm) / duration × 60`（mm/min）を決める指定です。Marlin の加速度やファームウェア設定によって実際の所要時間は変わり、厳密な移動時間を保証しません。公開API、`MotionLimits`、`MotionTransport`はmm/minを使用し、G0/G1へはその値をそのまま送ります。

絶対位置への移動は次のように指定します。

```cpp
controller.moveTo(motion::Axis::X, 10.0, 30.0); // X=10 mm、30 mm/min (0.5 mm/s)
```

XY/Zを同時に補間する場合は、座標をひとまとめにした`Position`を渡します。
Marlinには1つのG1として送信し、全軸が同じ移動時間で目標に到着します。

```cpp
controller.moveTo({100.0, 100.0, 0.0}, 600.0); // XYを同時に(100, 100)へ
```

XYの全円は、現在位置からの中心オフセットで指定します。次の例は現在位置から
X方向に10mmの位置を中心とする反時計回りの円です。

```cpp
controller.moveArcXY(10.0, 0.0, false, 600.0); // G3、直径20mmの全円
```

円弧は現在位置・中心オフセット・XY移動範囲・円周距離・所要時間を検査し、
G2/G3を送ってM400完了後に位置を再取得します。

XZ平面の円は同じ検査と完了待ちを行う`moveArcXZ()`でも実行できます。
Marlin側で`CNC_WORKSPACE_PLANES`が有効である必要があります。送信時に`G18`でXZ平面を
選択し、I/KオフセットのG2/G3を送信後、`G17`でXY平面へ戻します。

### 移動を順番に実行して停止時間を入れる

たとえば、X 軸を 100 mm へ移動し、続けて 50 mm へ移動してから、その位置で 500 ms 待つ場合は次のように書けます。接続済みで、物理原点に合わせて `setCurrentPosition({0.0, 0.0, 0.0})` を呼び出した状態を前提とします。

```cpp
#include <chrono>
#include <thread>

controller.moveTo(motion::Axis::X, 100.0, 600.0); // X=100 mm へ、600 mm/min (10 mm/s)
controller.moveTo(motion::Axis::X,  50.0, 600.0); // X=50 mm へ、600 mm/min (10 mm/s)
std::this_thread::sleep_for(std::chrono::milliseconds(500)); // 停止位置で500 ms待つ
```

`moveTo()` は同期呼び出しで、各移動について Marlin の `M400` による完了待ちを行ってから戻ります。そのため、500 ms の待機は X=50 mm への移動完了後に始まります。待機中はこのプログラムから次の移動コマンドを送りません。これはアプリケーション側の待機であり、専用のシーケンス API ではありません。

`M400` がタイムアウトまたはエラーになった場合、移動APIとCLIの `move` は `M410`（Quickstop）をベストエフォートで送信し、失敗を通知します。`M410` の応答があっても物理的に停止したことは確認できず、位置は不明として扱ってください。ファームウェアが `EMERGENCY_PARSER` を有効にしていない場合、`M410` が移動完了待ちに割り込めないことがあります。タイムアウトを待たずに止める必要があるときや、動作が続いているときは、機器の非常停止または電源遮断手段を使ってください。生G-codeで個別に `M400` を送る操作には、この自動Quickstop処理は適用されません。

この例を使う `MotionLimits` は、少なくとも X の最大座標が 100 mm 以上、1 回の最大移動距離が 100 mm 以上、最大送り速度が 600 mm/min 以上である必要があります。また、最初の移動の見積もり所要時間は 10 秒なので、最大移動時間を 10 秒以上、コマンド timeout をその値以上に設定してください。実機に合わせた移動範囲・送り速度を設定し、安全を確認してから実行してください。

## 4. エラー処理とライフタイム

- `MotionController` は `std::unique_ptr<MotionTransport>` を受け取り、通信 transport の所有権を持ちます。
- `connect()` はポートを開くだけでなく、ファームウェア識別応答も確認します。失敗時は例外を送出し、接続を閉じます。
- 無効な制限や数値は `std::invalid_argument`、移動範囲・速度・時間の超過は `std::out_of_range`、未接続・位置不明・通信失敗は `std::runtime_error` 系の例外になります。
- 移動結果の問い合わせを含む transport 操作が失敗すると、現在位置は不明になります。失敗後に推定位置だけで動きを継続しないでください。
- `disconnect()` とデストラクターは通信ポートを閉じます。接続後に例外が起きる可能性を考慮し、アプリケーションでは RAII と例外境界を使用してください。
- `MotionController` を複数スレッドから同時操作する同期機構はありません。呼び出し側で直列化してください。
- `MarlinTransport::sendCommand` は任意の G-code を送れる低レベル API です。`MotionController` の制限を迂回できるため、通常のアプリケーションでは使わず、読み取り系の診断などに限定してください。

## 5. クラス早見表

| 型 | 役割 | 利用者 |
| --- | --- | --- |
| `motion::MotionController` | 制限チェック、位置確実性、同期移動を扱う主 API | 通常はこちらを使う |
| `motion::MotionLimits` | 各軸範囲、最大距離、最大送り速度 (mm/min)、時間上限 | 必ず実機条件に合わせて設定 |
| `motion::MotionTransport` | 接続、位置、移動を抽象化するインターフェース | 別機器・モックの実装者 |
| `motion::MarlinTransport` | Linux USB シリアル上の Marlin G-code transport | Creality/Marlin 利用時 |
| `motion::Axis` / `motion::Position` | XYZ 軸と mm 座標 | API 入出力 |

## 6. 初めて実機を操作する人へ

> **重要:** `make test` は実機を試験しません。ライブラリ API の `move` / `moveTo` は呼び出すと実機を動かします。実機を動かす試験は、試験担当者が機器の状態を確認して明示的に許可する手動試験です。

### CLI の外部設定

CLI の移動範囲と省略時の送り速度は、リポジトリルートの [`marlincontroller.toml`](../marlincontroller.toml) で設定します。必要な値に編集してください。

```ini
[limits]
x_mm = 220
y_mm = 320
z_mm = 320

[motion]
default_feedrate_mm_min = 1000
```

起動時に `--config` で指定します。

```bash
./build/MarlinController --port /dev/ttyUSB0 --config marlincontroller.toml
```

設定項目はすべて正の有限数です。空行と `#` コメントを使用できます。現在のCLIが必要とするTOMLテーブルと数値設定を受け付け、未知キー・セクション、重複、無効値、ファイル読み込み失敗はエラーになり接続・移動を開始しません。設定ファイルを指定しない場合は X=220、Y=320、Z=320 mm、既定速度1000 mm/minを使用します。対話中は `limits <X_mm> <Y_mm> <Z_mm>`（例: `limits 220 320 320`）で上限を変更できます。3つの値は mm 単位で、すべて正の有限数である必要があり、入力全体が有効な場合にのみ現在のセッションに反映されます。

### CLI から G-code を手入力する

対話プロンプトへG-codeを1行ずつ直接入力すると、確認後にMarlinへ送信し、応答を表示します。`G91`のようなモード変更を送った後に、次の行で移動コマンドを入力できます。

```text
> G91
生G-codeを送信します。アプリの移動制限を迂回する可能性があります。送信しますか？ [y/N]: y
ok
> G1 X5 F120
生G-codeを送信します。アプリの移動制限を迂回する可能性があります。送信しますか？ [y/N]: y
ok
```

`G` / `M` / `T`で始まるコマンド（例: `G91`, `G1 X5 F120`, `M119`）を直接受け付けます。各行ごとに送信確認があります。これは `move` のソフトリミットや位置管理を適用しない低レベル機能で、移動、原点復帰、モード変更、設定変更など、Marlinの状態を変えうるコマンドを送信できます。送信後は位置・原点状態を不明にします。通常の `move` を再開するには、安全を確認したうえで `home` または `origin` により位置を確定してください。G-codeの機器への影響を確認してから使用してください。

1. **機械の情報を確認する。** 基板・Marlin の構成、シリアルデバイスとボーレート、モーターと軸の対応、機械的な移動範囲、非常停止または電源遮断方法を確認します。
2. **まず接続だけ確認する。** 付属 CLI を起動し `M115` のファームウェア応答と `M119` のエンドストップ状態を確認します。初回は `G28` の確認に応じず、移動しません。`M119` だけでは物理スイッチの配線や正常動作は証明できません。ソフトウェアが搭載モーター軸を自動判定することもありません。
3. **原点を確定する。** スイッチを使う場合は配線と Marlin の設定・作動、全軸の安全な移動経路を確認してから `home` の確認に応じます。`home` は XYZ 全軸に `G28` を送ります。実行中は開始メッセージ、Marlinから届く応答、応答がない場合は5秒ごとの経過表示を出します。ファームウェアが完了応答を返さない場合は最大120秒待ってタイムアウトします。軸が動き続ける・逆方向へ動く場合、アプリのタイムアウトを待たず非常停止または電源遮断など機器の安全手順を優先してください。アプリから方向を反転するものではなく、移動方向は配線とMarlin設定に依存します。原点復帰後に `echo:Unknown command: "M420 S1"` が表示される場合、このCLIはMarlinの応答終端まで読み取ったうえで、その既知のベッドレベリング復元警告に限り原点復帰を続行します。ベッドレベリング復元機能は利用できていないため、必要な場合はMarlin設定を確認してください。これ以外の `Unknown command` やファームウェアエラーは失敗として扱います。スイッチなしの場合は機器の安全な手順で全軸を手動で原点に合わせ、`origin` を使います。
4. **移動上限を確認する。** CLI の初期値は X=220、Y=320、Z=320 mm です。これはソフトウェア上の上限で、機械の安全性やファームウェア設定を保証するものではありません。実機の可動範囲がこれより小さい場合は、移動前に `limits <X_mm> <Y_mm> <Z_mm>` を実際の上限値に置き換えて入力してください（例: `limits 200 300 300`）。ライブラリ利用時は `MotionLimits` に実機に合った上限を指定し、原点位置を `setCurrentPosition` で記録します。
5. **移動を明示的に許可して、確認済みの 1 軸だけ小さく動かす。** 搭載・配線・Marlin 設定を確認した軸だけを対象とし、周囲に人・工具がないこと、非常停止できることを確認してから、たとえば `move(Axis::X, 1.0, 1s)` のような低速・短距離の試験を行います。これはサンプル値であり、実機の安全性を保証しません。機器に適さない場合は実行しないでください。
6. **結果を照合する。** 動作方向・距離・異音・Marlin の応答を監視し、`M114` の推定座標と物理的な動きを比べます。脱調や位置ずれ、タイムアウトなどがあればすぐに中止し、再原点設定するまで次の移動を行いません。複数軸を試す場合も、まず各軸を個別に確認してから、別途許可を得て複数軸動作を試します。

各段階で安全条件を確認できない場合は、移動せず接続確認で止めてください。詳細な試験記録・中止条件は [開発者向けガイド](DEVELOPMENT.md) に記載しています。
