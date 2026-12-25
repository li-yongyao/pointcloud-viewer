<p align="center">
  <img src="assets/icon.png" width="128" alt="Point Cloud Viewer icon">
</p>

# 点云预览工具 Point Cloud Viewer

> A lightweight point cloud viewer in Rust (egui + wgpu) — multi-file overlay, 3D box selection with face handles and cropping, distance measurement. PLY/PCD/XYZ/LAS/LAZ. Single-file binaries for Windows and Linux.

Rust + egui + wgpu 写的轻量点云预览工具，类似 CloudCompare 的基础版：打开快、单文件免安装、框选测距顺手。
支持 Windows 和 Linux，界面中文（运行时自动加载系统 CJK 字体）。

![截图：双文件重叠显示 + 坐标轴 + 三维框选盒（六面手柄）+ 盒内高亮](docs/screenshot.png)

## 下载

到本仓库的 **Releases** 页下载对应平台的单文件，免安装：

- **Windows**：`pointcloud-viewer-windows-x86_64.exe`，双击运行。把 .pcd/.ply/.xyz/.las/.laz 的默认打开方式设为它之后，双击点云文件直接打开，文件图标也是应用图标（图标已嵌入 exe）。
- **Linux**：`pointcloud-viewer-linux-x86_64`，`chmod +x` 后运行。

> Windows 首次运行可能弹出 SmartScreen「Windows 已保护你的电脑」：这是未签名 exe 的常规提示，点「更多信息」→「仍要运行」即可。源码公开在本仓库，exe 由 GitHub Actions 从源码自动编译。

## 功能

- **多文件重叠显示**：一次拖入多个文件、多次拖入追加；命令行可传多个路径。侧栏文件列表勾选控制每个文件显示/隐藏，多个同时勾选即重叠显示；✕ 移除单个文件，「清空全部」清空。不带参数启动是空场景，`--demo` 才加载内置演示点云（侧栏也有「添加演示点云」按钮）
- **三维框选**：场景中一个橙色线框长方体（AABB，半透明面），盒内点实时高亮
  - 盒子六个面各有一根向外凸起的短杆 + 小球（X 面红、Y 面绿、Z 面蓝，背面半透明）：直接拖小球调整该方向的长/宽/高，只动该面、对面不动
  - 侧栏六个参数调盒子（中心 XYZ + 尺寸 XYZ）；Shift + 左键拖移动盒子；Ctrl + 滚轮缩放盒子；方向键 / PgUp / PgDn 微调
  - 按钮：盒子重置到中心 / 盒子适配选中点 / 盒子 = 整个包围盒；统计所有可见文件盒内点数，可合并导出选中点 XYZ 或 binary PCD（带 intensity/RGB）
  - **裁剪**：侧栏「删除盒内点」/「只保留盒内点」作用于所有可见文件（仅内存，不改原文件），Ctrl+Z 或「撤销裁剪」按钮撤销上一次裁剪
  - 框选模式内可切换「矩形框选」（屏幕矩形，穿透深度）
- **测距**：点击吸附到所有可见文件中的最近点（12px 容差），多点折线测距；底部中间小条实时显示总长和最近一段，侧栏显示每段距离、XYZ 差值和总长；右键单击或按钮清除
- **坐标轴**：XYZ 三轴，X 红 / Y 绿 / Z 蓝；正方向实线 + 箭头 + 字母标签，负方向虚线半透明，一眼分清正负。可开关，位置可选世界原点或包围盒中心，轴长按包围盒自适应
- **悬浮 UI**：模式切换在窗口左上角半透明悬浮条（浏览 / 框选 / 测距）；左下角半透明按钮（重置视角、顶视/前视/侧视、坐标轴开关）；左侧信息栏可隐藏/恢复，隐藏时悬浮 UI 照常可用
- **信息面板**：点文件列表里的文件名，侧栏显示该文件的格式、点数、字段（RGB/intensity）、包围盒尺寸、质心
- **颜色模式**：按高度渐变（多文件共用同一高度范围）/ 原始 RGB / 按强度 / 纯色；点大小 1~10 px 实时调
- **设置持久化**：点大小、颜色模式、坐标轴开关/位置改动后自动保存为默认，下次打开按这个来；可设「启动时默认隐藏信息栏」「打开文件后自动适配视角」。配置文件：Windows `%APPDATA%\pointcloud-viewer\settings.toml`，Linux `~/.config/pointcloud-viewer/settings.toml`（TOML 风格 key=value，可手改；不存在或损坏时用默认值正常启动）
- **渲染**：wgpu 自定义 shader，instanced 四边形画点，每文件一次 draw call，百万级点流畅。相机 CloudCompare 式（Z 轴向上）：左键拖旋转、右键/中键拖平移、滚轮缩放

## 支持格式

| 格式 | 说明 |
|---|---|
| PLY | ascii / binary（小端、大端），读 vertex 的 xyz + rgb + intensity |
| PCD | ascii / binary / binary_compressed（含 LZF 解压） |
| XYZ / TXT / CSV | 每行 `x y z`，可带 rgb / intensity 列 |
| LAS / LAZ | 读 xyz + intensity + rgb（纯 Rust `las` crate，含 LAZ 解压）。地理坐标（UTM 等大偏移）自动平移到包围盒中心显示，信息面板注明偏移，导出时自动还原原始坐标 |

## 快捷键

| 按键 | 作用 |
|---|---|
| 1 / 2 / 3 | 浏览 / 框选 / 测距模式 |
| 4 / 5 / 6 | 顶视 / 前视 / 侧视 |
| Ctrl + Z | 撤销上一次裁剪 |
| H | 隐藏/显示左侧信息栏 |
| Shift + 左键拖 | 框选模式下移动盒子 |
| Ctrl + 滚轮 | 框选模式下缩放盒子 |
| 方向键 / PgUp / PgDn | 微调盒子位置 |
| 左键拖 / 右键·中键拖 / 滚轮 | 旋转 / 平移 / 缩放视角 |

## 从源码编译

需要 Rust stable 工具链（https://rustup.rs）。

### Linux

```bash
git clone <本仓库地址>
cd pointcloud-viewer
cargo run --release                       # 空场景，拖文件进来
cargo run --release -- --demo             # 内置演示点云
cargo run --release -- a.pcd b.ply        # 打开多个文件
```

中文界面依赖系统 CJK 字体，Ubuntu 一般自带 Noto Sans CJK；没有的话 `sudo apt install fonts-noto-cjk`，也可以用环境变量指定字体：`PCV_FONT=/path/to/font.ttc cargo run --release`。

Linux 桌面快捷方式示例（路径换成实际位置，图标用 `assets/icon.png`）：

```ini
[Desktop Entry]
Type=Application
Name=点云预览
Exec=/home/user/pointcloud-viewer-linux-x86_64 %F
Icon=/home/user/pointcloud-viewer-icon.png
Categories=Graphics;Science;
MimeType=application/octet-stream;
```

### Windows

1. 安装 Rust：到 https://rustup.rs 下载 `rustup-init.exe` 运行，默认选 stable + MSVC 工具链（需要 Visual Studio Build Tools 的「使用 C++ 的桌面开发」工作负载，rustup 安装时会提示）
2. 在工程目录打开 PowerShell 或 cmd：

```powershell
cargo run --release
cargo run --release -- --demo
cargo run --release -- D:\data\a.pcd D:\data\b.ply
```

中文界面自动加载 `C:\Windows\Fonts\msyh.ttc`（微软雅黑）。应用图标在构建时由 `build.rs` 嵌入 exe（MSVC 用 Windows SDK 的 `rc.exe`，MinGW 交叉编译用 `windres`；找不到资源编译器时跳过图标、构建不失败）。

### 工具命令

```bash
# 加载文件并打印点数/包围盒/属性（验证解析）
cargo run --release --example check_cloud -- cloud.pcd

# 无显示器离屏渲染一帧存 PNG（多文件重叠 + 坐标轴 + 三维盒六面手柄 + 高亮）
cargo run --release --example offscreen -- out.png            # 演示双文件场景
cargo run --release --example offscreen -- --empty out.png    # 空场景（只有坐标轴）
cargo run --release --example offscreen -- a.pcd b.ply out.png

cargo test   # 单元测试：解析（含 LAS/PCD 写读）/相机/视角预设/框选/裁剪撤销/面手柄拖拽/Ctrl滚轮/多文件/坐标轴/测距/设置读写
```

## 代码结构

| 文件 | 内容 |
|---|---|
| `src/main.rs` | egui 界面、文件列表、模式交互、拖拽打开、CJK 字体加载 |
| `src/scene.rs` | 多文件集合：可见性、合并包围盒、跨文件框选/选点、裁剪与撤销 |
| `src/cloud.rs` | 点云数据、包围盒、颜色模式、演示点云 |
| `src/loader.rs` | PLY / PCD（含 LZF 解压）/ XYZ / LAS·LAZ 解析，binary PCD 写出 |
| `src/camera.rs` | 轨道相机、投影 |
| `src/selection.rs` | 三维盒（Box3）、面拖拽/Ctrl 滚轮纯函数、矩形框选、点击选点、测距（多线程分块） |
| `src/overlay.rs` | 坐标轴、选择盒线框/面、六面手柄（短杆+球）几何生成 |
| `src/settings.rs` | 设置持久化：settings.toml 路径/读写（容错解析，零新依赖） |
| `src/render.rs` | wgpu 点云管线（每文件独立 buffer）+ 覆盖线管线、egui paint callback |

## 已知限制

- 只做预览：没有配准、滤波、法向量、网格化等 CloudCompare 高级功能
- 三维框选是轴对齐盒子（AABB），不支持旋转盒子（OBB）；拖角点同时改两个方向未做，六个面的小球一次改一个方向
- 某个面正对相机时（法线朝向视线）拖它的小球几乎不动（屏幕投影塌缩），转一下视角再拖
- 矩形框选穿透深度方向，没有多边形/刷选
- 测距吸附容差固定 12px，点云很稀疏时可能点不中
- PLY 只读 vertex element；PCD 的 `COUNT > 1` 字段只取第一个分量
- 导出 XYZ / binary PCD（多文件合并导出）；裁剪撤销只有一级
- 坐标轴/盒子线框不做深度遮挡（始终可见，方便定位）

## License

[MIT](LICENSE) © 2026 Yongyao Li
