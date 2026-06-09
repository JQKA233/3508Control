# PyQt 上位机

这个目录提供一个可直接联调 `STM32 + C620/M3508` 的 PyQt 串口上位机。

## 功能

- 自动扫描串口并连接 `115200 8N1`
- 选择目标电机 `ID 1~8`
- 发送 `SET / ID / STOP / GET / HELP` 指令
- 用滑条和数值框调节电流指令 `-16384 ~ 16384`
- 解析单片机返回的 `READY / OK / FB` 文本协议
- 实时显示 `ecd / rpm / current / temp / tick`
- 保存滚动日志，便于联调

## 使用 uv

```bash
cd pc_host
uv sync
uv run python main.py
```

如果你想进虚拟环境再手动执行：

```bash
cd pc_host
uv sync
source .venv/bin/activate
python main.py
```

Windows:

```powershell
cd pc_host
uv sync
uv run python main.py
```

## 和单片机协议对应

- `ID n`
- `CUR x`
- `SET n x`
- `STOP`
- `GET`
- `HELP`

反馈格式：

- `READY ID 1`
- `OK SET ID 1 CUR 3000`
- `FB ID 1 ECD 4096 RPM 120 CUR 2950 TEMP 36 TICK 1234`
- `FB ID 1 OFFLINE`

## 使用建议

- 第一次上电后先点“连接”，确认日志里能收到 `READY ID 1`
- 再点击 `GET` 或直接发送 `SET 1 0`
- 若电机在线，界面右侧会显示反馈状态
- 如果总线反馈频率很高，建议关闭界面的“周期 GET”
