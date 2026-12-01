# zmk-feature-pointer-accel

ZMK 用のポインター加速 input processor です。小径トラックボールで
「ゆっくり転がすと精密、素早く転がすと遠くまで」を両立させます。
パラメーターは [zmk-feature-custom-settings](https://github.com/cormoran/zmk-feature-custom-settings)
に登録され、DYA Studio の「詳細設定」からファームを書き換えずに変更・保存できます。

## 使い方

```yaml
# config/west.yml
- name: zmk-feature-pointer-accel
  remote: <your remote>
  revision: <sha>
```

```dts
#include <input/processors/pointer_accel.dtsi>

&zip_pointer_accel {
    min-percent = <100>;   /* 遅いときの倍率 (%) */
    max-percent = <200>;   /* 速いときの倍率 (%) */
    speed-low = <400>;     /* この速度 (counts/s) 以下は min-percent */
    speed-high = <3000>;   /* この速度以上は max-percent */
};

trackball_listener {
    input-processors = <... &zip_pointer_accel>;
};
```

```conf
# central の .conf
CONFIG_ZMK_POINTER_ACCEL_SETTINGS=y
```

速度は、この processor に届いた値で測ります（1 秒あたりのカウント数）。
スケーラーの後ろに置くと、スケーラーの倍率を反映した速度になります。
REL_X / REL_Y 以外（ホイールなど）はそのまま通します。

## 設定項目（サブシステム `ptr_accel`）

| キー | 型 | 既定値 | 内容 |
| --- | --- | --- | --- |
| `enabled` | bool | true | 加速の有効/無効 |
| `min_percent` | 10–1000 | 100 | 遅いときの倍率 (%) |
| `max_percent` | 10–2000 | 200 | 速いときの倍率 (%) |
| `speed_low` | 0–100000 | 400 | 加速が始まる速度 (counts/s) |
| `speed_high` | 0–100000 | 3000 | 最大倍率に達する速度 (counts/s) |

`speed_low` と `speed_high` の間は smoothstep で滑らかにつなぎます。
実行時設定を有効にする場合、インスタンスは 1 つだけにしてください。

## スクロールの加速と慣性

スクロールレイヤー（`zmk,input-processor-runtime-input-processor` の xy-to-scroll など）を
この processor より前に置くと、ホイール（REL_WHEEL / REL_HWHEEL）にも別の加速カーブが掛かります。
さらに `scroll-inertia` を設定すると、素早く弾いてボールが止まった後もスクロールが続き、なめらかに減速します。
ボールに触れる（動かす）か、どれかのキーを押すと止まります。

```dts
&zip_pointer_accel {
    scroll-max-percent = <400>;     /* 速く回したときのスクロール倍率 (%) */
    scroll-speed-low = <150>;       /* 加速が始まる速度 (ホイール単位/s) */
    scroll-speed-high = <700>;      /* 最大倍率になる速度 */
    scroll-inertia = <50>;          /* 慣性: 100ms ごとに残す速さ (%)。0 で無効 */
    scroll-inertia-speed = <500>;   /* これより速く弾いたときだけ慣性 */
};
```

| キー | 型 | 既定値 | 内容 |
| --- | --- | --- | --- |
| `scroll_enabled` | bool | true | スクロール加速の有効/無効 |
| `scroll_min_percent` | 10–1000 | 100 | ゆっくり回したときの倍率 (%) |
| `scroll_max_percent` | 10–2000 | 100 | 速く回したときの倍率 (%) |
| `scroll_speed_low` | 0–100000 | 150 | 加速が始まる速度 |
| `scroll_speed_high` | 0–100000 | 700 | 最大倍率になる速度 |
| `scroll_inertia` | 0–95 | 0 | 慣性 (100ms ごとに残す速さ %)、0 で無効 |
| `scroll_inertia_speed` | 0–100000 | 500 | 慣性が始まる最低速度 |

速度の単位は、この processor に届いたホイール値の 1 秒あたりの量です（高解像度スクロールでは 16 = 1 ノッチ）。
