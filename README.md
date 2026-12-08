# gyrolook — 给 GTA V（毛子版 / macport 内核）加陀螺仪视角

成品：`libgyrolook-v10.dylib`（arm64，min iOS 15.0），注入后用签名工具重签即可。

---

## 1. 它做了什么

游戏每帧会调用 `compat_TouchLookTake(float *x, float *y)` 取走这一帧的视角增量
（取走即清零，返回 1 表示有新值）。这是触摸拖拽转视角的必经之路。

dylib 在启动后 2 秒（等 App 完全起来）：

1. `dlsym` 拿到 `compat_TouchLookTake` 的真实地址，存进 `g_orig`
2. 扫主程序（镜像 0）的 `__DATA` / `__DATA_CONST`，把指向它的函数指针换成 `hook_LookTake`
3. 起 `CMMotionManager`（120 Hz，独立队列）读角速度
4. 启动 0.5 s 一次的定时器，尝试判断当前是否在载具里

`hook_LookTake` 每次被调用时：先调原始函数（触摸视角不受影响），再把陀螺仪增量
加到 `*x / *y` 上，返回 1。

### 轴解算（踩过两个坑才对的版本）

```
up    = -gravity 归一化
right = up × (0,0,1) 归一化        // (0,0,1) 是屏幕法线/设备 z 轴
yaw   = -(角速度 · up)             // 绕竖直轴 → 左右看（负号是实测翻正的）
pitch = 角速度 · right             // 绕屏幕水平轴 → 上下看
```

`up` 与 `right` 天然正交，**不会串轴**。平放桌面时退化，自动回退到设备轴。

踩过的坑（记下来别再犯）：

| 版本 | 错误 | 现象 |
|---|---|---|
| v1–v3 | `gl_log` 内部调用了自己 | 栈溢出，窗口铺满即闪退，日志为空 |
| v3 | 把 `g_orig` 写成了自己 | 进入游戏后第一次取视角就爆栈 |
| v5–v6 | 用 `rotationMatrix` 且方向搞反 | 左右转 → 视角往左下斜着跑，上下完全无反应 |
| v9 | 死区加在"每帧增量"上 | 慢慢转时每帧增量低于阈值被清零 → 只有大幅度才动 |

## 2. 配置（`Documents/gyrolook.cfg`，改完**重启 App** 生效）

| 键 | 默认 | 说明 |
|---|---|---|
| `enabled` | 1 | 0 = 整个关掉 |
| `sensitivity` | 100 | 越大转得越快；实测舒适区 80~130 |
| `invert_x` | 0 | 左右反了改 1 |
| `invert_y` | 0 | 上下反了改 1 |
| `deadzone` | 0.03 | **单位 rad/s**，约 1.7°/s；静止漂移就加大，慢速不响应就减小 |
| `smoothing` | 0.5 | 帧级平滑，越小越顺但越拖 |
| `filter` | 0.55 | 角速度低通，0.4 更顺 / 0.7 更跟手 |
| `max_per_frame` | 20 | 单帧限幅，与游戏自身量级一致 |
| `vehicle` | off | off / half / full —— **注意：载具判定目前不生效，见第 5 节** |
| `debug` | 0 | 1 = 每秒输出原始角速度与重力，用于标定 |

实测舒服的一组（本机）：`sensitivity=100, deadzone=0.02, smoothing=0.35, filter=0.55`。

## 3. 重新构建

源码在本目录，构建走 GitHub Actions（无需本地 Mac）：

```bash
./build.sh probe   # 只记录不改行为
./build.sh live    # 正式版
```

或在 `QiMing1111/gyrolook` 仓库 → Actions → `build-dylib` → Run workflow（mode=live），
产物在 artifact 里下载。

> runner 必须用 `macos-15` / `macos-latest`；`macos-14` 在该账号下会被秒取消。

## 4. 打包与签名

```bash
# 用工具自己的「添加第三方库」注入最省事：
#   包   : GTAV-clean-unsigned.ipa
#   库   : libgyrolook-v10.dylib
#   路径 : @rpath     目录: Frameworks/
```

也可以自己注入（工具会把 dylib 放在 `.app` 根目录并弱链接，同样能加载）：

```bash
python3 ipa_tool.py inject 原包.ipa libgyrolook.dylib \
  --dest Payload/GTAV.app/Frameworks/libgyrolook.dylib \
  --lc-path @rpath/libgyrolook.dylib -o 输出.ipa
```

签名工具必须**签嵌套 dylib**（它自己注入的会签，手动塞进去的不会）。

## 5. 已知限制

- **载具状态判定没生效**：日志里从未出现 `state: vehicle`。当前等价于 `vehicle=full`，
  即车里视角仍跟手转。用户接受此现状（"车里灵敏度略高，但不影响"）。
  若要修，需要先确认一个可靠信号：
  - `compat_SetTouchContext` 的入参枚举值（hook 后打印两次进出车的值即可确定）
  - 或 `TCOverlay` 的 `_steerButton` 可见性（当前 KVC 查找没抓到）
- **版本绑定**：符号 `compat_TouchLookTake` 的签名在两个已知版本
  （`最终版27日` build 1、`汉化版v3.2`、`BlackPort` build 29）里一致，
  都是 `int(float*, float*)`，所以同一个 dylib 可直接用于这三份包。
- 以后游戏更新若改了该函数签名，需要重新验证：看进程里 `target` 与 `hook` 地址是否不同、
  以及 `calls=` 是否每秒有几十次。

## 6. 排错

| 症状 | 检查 |
|---|---|
| 一启动就闪退 | `Logs/crash-*.txt` 栈里第一个 `libgyrolook` 帧 |
| 进了游戏但没反应 | `gyrolook.log` 是否有 `rebound N slot(s)`（N≥1）与 `target≠hook` |
| 完全不跟手 | cfg 是否生效（日志 `cfg:` 行）；`calls=` 是否 >0 |
| 视角发飘 | `deadzone` 加大到 0.05 |
| 慢慢转不动 | `deadzone` 减小到 0.015 |
| 想恢复默认 | 删掉 `gyrolook.cfg` 重启 |
