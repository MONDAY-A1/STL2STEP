# STL2STEP

> [!WARNING]
> ** AI 辅助项目 · 维护与责任声明**
>
> 本项目的代码和文档由 AI 生成。本人精力和能力有限，无法承诺后续维护、修复问题或提供技术支持，也无法保证转换结果准确、完整或适合特定用途。
>
> 如将本工具、源码或转换结果用于自己的项目，请自行验证尺寸、结构、安全性和适用性，并自行承担使用、修改、集成、制造及分发产生的风险与责任。在适用法律允许的范围内，本人不承担由此产生的损失或连带责任。

STL2STEP 是一款 Windows x64 桌面工具，用于将 3D 打印社区分享的 **STL 零件网格重建为 STEP 三维模型**，方便在 SolidWorks 等 CAD 软件中修改零件、添加特征和进行装配。转换在本机完成，无需安装 SolidWorks。

STL 只记录三角网格。工具会尝试识别平面、圆柱面、圆锥面等几何特征，并在导出前回读 STEP。重建结果可能包含曲面体或局部偏差，无法恢复原始草图、尺寸约束和参数化特征树，也不会自动生成带标注的二维工程图。

## 转换示例

下面是同一个 40 × 30 × 13 mm 的台阶试块。重建后，底板、凸台和圆角的分界清晰可见。点击图片可查看原尺寸截图。

| 原始 STL · 1,408 个三角面 | 重建 STEP · 1 个实体，35 个面 |
| :---: | :---: |
| [![台阶试块的 STL 网格预览](docs/images/stl-input.png)](docs/images/stl-input.png) | [![台阶试块重建后的平面、圆柱面和圆环面](docs/images/step-result.png)](docs/images/step-result.png) |

<details>
<summary>查看偏差检测示例 · 圆柱面超出目标偏差</summary>

这个圆柱样件的曲面目标偏差是 0.10 mm，选中位置的偏差约为 0.1345 mm。可用图中左右箭头逐点复核，再决定是否采用重建结果。

![圆柱样件的超差位置与偏差测量值](docs/images/deviation.png)

</details>

## 从 STL 到 SolidWorks

1. 点击「文件」或「文件夹」添加模型。STL 通常不记录单位，请先确认源模型使用毫米还是英寸。
2. 设置平面和曲面的目标偏差，点击「开始转换」。用预览对照 STL 与 STEP，查看「偏差检测」和「报告」中的警告。
3. 点击「导出 STEP」。需要留存验证数据时，在保存窗口勾选「同时导出 JSON 报告」。
4. 在 SolidWorks 中打开 STEP，运行导入诊断，核对实体与曲面体数量。修改或制造前，用已知尺寸复核比例、孔径、孔距、壁厚和配合面。未测量的偏差不能按零处理。

使用社区模型前，请确认原作者的许可允许相应的修改和分发。

## 从源码构建

仓库只提供源码及构建所需资源。请在 Windows x64 上安装 64 位 Python 3.13，并确认可用 `tar.exe`。在新克隆的仓库根目录打开 PowerShell 执行以下命令。

```powershell
Set-Location .\开发
$env:PYTHONUTF8 = "1"
py -3.13 -m venv .venv
$python = ".\.venv\Scripts\python.exe"
& $python -m pip install -r requirements-qt.txt
& $python tools/bootstrap.py
& $python build.py --pack
& $python qt/build_bridge.py
& $python qt/freeze.py
& $python qt/package.py --from-source
```

首次恢复工具链需要联网。脚本按 [依赖清单](开发/tools/dependencies.json) 下载并校验 MSYS2 软件包，在 `%LOCALAPPDATA%\STL2STEP-sdk` 下构建依赖。镜像缺少指定版本时，需补齐与清单哈希一致的归档。

**新版桌面程序位于 `开发\build\glass\STL2STEP.exe`。** 中间步骤 `build.py --pack` 会写入或替换 `发布\STL2STEP.exe`，该文件使用旧界面。最后一步的 `--from-source` 会校验本次本地构建生成的引擎摘要。省略此参数时仅接受原版 1.9.2 引擎包。

## 命令行与测试

以下命令在 `开发` 目录执行。将示例中的输入路径换成自己的 STL 路径。

```powershell
$app = ".\build\glass\STL2STEP.exe"
& $app convert ".\part.stl" --unit mm --output ".\part.step" --report ".\part.json" | Out-Host
```

自动化流程应读取 JSON 中的 `output` 获取实际保存路径。同名文件可能触发自动编号。请同时检查 `step_published`、`readback_completed`、`review_reasons` 和 `result.solid_valid`，确认输出是否满足后续建模要求。

运行以下命令即可生成标准件、验证转换引擎，再检查新版程序的单件转换、批量转换和报告导出。

```powershell
& $python tests/regression.py --fixtures
& $python qt/report_test.py
```

## 源码与依赖

- [开发/src](开发/src) 包含 C++ 几何重建、偏差测量和 STEP 读写代码。
- [开发/qt](开发/qt) 包含 PySide6 界面、原生接口和桌面打包脚本。
- [开发/tests](开发/tests) 包含回归测试和 [SolidWorks 导入示例](开发/tests/ImportCheck.cs)。示例使用 SolidWorks 2024 的本地安装路径，请按实际环境调整。

本项目使用 Open CASCADE Technology、Eigen、Qt、PySide6 等第三方组件。相关许可归各自权利人所有，详见 [内核打包脚本](开发/pack.py)、[Qt 打包脚本](开发/qt/package.py)、[LGPLv3](开发/qt/LGPL3.txt) 和 [GPLv3](开发/qt/GPL3.txt)。这些许可文本用于第三方组件。
