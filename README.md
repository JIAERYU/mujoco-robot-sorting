# MuJoCo 双连杆机械臂分拣

一个桌面分拣教学项目：比较两组臂长的可达范围，用固定俯视 RGB-D 相机定位红蓝方块，再用双指夹爪模拟搬运。这里是 Python 与 MuJoCo 模型源码，不包含离线依赖包、安装器或实机控制参数。

## 运行

建议使用 64 位 Python 3.10–3.12，在仓库根目录安装依赖后运行：

```sh
python -m pip install -r requirements.txt
python run.py
python run.py --long
python run.py --xy --headless
python check.py
```

- `--long`：切换到加长模型；`--xy`：使用已知坐标，便于隔离相机问题。
- `python check.py --vision`：用仿真相机自检，需要可用的 OpenGL 环境。
- `standard.xml` 和 `long.xml` 可单独在 MuJoCo 查看；只加载 XML 不会执行 Python 分拣逻辑。
- 图形窗口中按 P 暂停、R 重演、T 切换视角、S 切换半速。

## 代码入口

| 文件 | 用途 |
| --- | --- |
| `build_scene.py` | 生成两个场景模型 |
| `vision.py` | 红蓝分割、用深度筛选上表面、按名义上表面高度反投影 |
| `controller.py` | 逆运动学、抓取与放置状态 |
| `run.py` / `check.py` | 交互演示 / 仿真验收 |

## 实验记录

[项目进展](docs/progress.md) · [机器视觉作品集](https://github.com/JIAERYU/robot-vision-log)

场景假设俯视、无遮挡且工位已知；未验证整机避碰。不要将仿真控制参数直接用于实机。
