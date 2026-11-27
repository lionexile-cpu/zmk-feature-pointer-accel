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
