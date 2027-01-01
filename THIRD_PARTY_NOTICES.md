# 第三方许可说明

根目录的 [PolyForm 许可](LICENSE) 适用于本项目有权按该许可提供的自有源码。
第三方内容及依其自身条款提供的依赖保留原有许可。以下区分 Git 源码检出、
构建或安装期间取得的内容，以及需要另行核对的随附素材。分发容器镜像、
固件、链接后的二进制或 Python wheel 时，应按实际包含的版本和组件检查
上游的版权声明、许可文本和其他分发条件。

## 构建和运行依赖

下表的依赖源码和上游二进制均未随当前 Git 树附带。

| 组件 | 许可及适用范围 | 取得方式 | 上游来源 |
| --- | --- | --- | --- |
| SCServo_Linux（Feetech SDK 分支） | MIT。固定版本的许可保留 FTServo 和 Aditya Kamath 的声明 | HAL 构建时通过 CMake FetchContent 获取并链接，提交固定为 `2933249d6965ff705e8da30c3777b429524b0413` | [固定版本 LICENSE](https://github.com/adityakamath/SCServo_Linux/blob/2933249d6965ff705e8da30c3777b429524b0413/LICENSE) |
| ament / colcon | ament_cmake、ament_index 和 colcon-core 上游使用 Apache-2.0 | 容器通过 apt 安装构建工具和 C++ 索引库。Python 索引库由 Python 项目依赖从固定提交取得 | [ament_cmake](https://github.com/ament/ament_cmake/blob/rolling/LICENSE), [ament_index 固定提交](https://github.com/ament/ament_index/blob/f019d6c40991799a13b18c9c3dcc583e3fde0381/LICENSE), [colcon-core](https://github.com/colcon/colcon-core/blob/master/LICENSE) |
| OpenCV | 本项目要求 OpenCV 4.7 或更新版本，上游主体使用 Apache-2.0。具体构建可包含另有条款的组件 | 通过 apt 安装并供感知与调试工具链接 | [OpenCV 4.7 LICENSE](https://github.com/opencv/opencv/blob/4.7.0/LICENSE) |
| nlohmann/json、cpp-httplib、toml++ | 各库使用 MIT | 主要通过 apt 安装。部分 CMake 目标可回退到从上游拉取 JSON v3.11.3 或 cpp-httplib v0.52.0 | [JSON](https://github.com/nlohmann/json/blob/v3.11.3/LICENSE.MIT), [cpp-httplib](https://github.com/yhirose/cpp-httplib/blob/v0.52.0/LICENSE), [toml++](https://github.com/marzer/tomlplusplus/blob/v3.3.0/LICENSE) |
| Zenoh C、C++、Python | 上游提供 EPL-2.0 或 Apache-2.0 | 镜像默认安装 C/C++ 1.8.0 的上游 Debian 包。RL 通过 pip 安装 `eclipse-zenoh>=1.8,<2` | [zenoh-c](https://github.com/eclipse-zenoh/zenoh-c/blob/1.8.0/LICENSE), [zenoh-cpp](https://github.com/eclipse-zenoh/zenoh-cpp/blob/1.8.0/LICENSE), [zenoh-python](https://github.com/eclipse-zenoh/zenoh-python/blob/main/LICENSE) |
| ESP-IDF | 框架主体使用 Apache-2.0。随 SDK 安装的组件、子模块和工具以各自的条款为准 | Docker 镜像构建时克隆 SDK 及其子模块并安装工具，默认 v5.5.4 | [ESP-IDF LICENSE](https://github.com/espressif/esp-idf/blob/v5.5.4/LICENSE) |
| rmpv、cbindgen、PyO3 | 固定版本分别为 MIT、MPL-2.0、MIT 或 Apache-2.0 | 由 Cargo 根据 IDL 解释器的 `Cargo.lock` 获取。cbindgen 用于构建，rmpv 和 PyO3 用于消息处理及 Python 接口 | [rmpv 1.3.1](https://docs.rs/crate/rmpv/1.3.1), [cbindgen 0.29.4](https://docs.rs/crate/cbindgen/0.29.4), [PyO3 0.29.0](https://docs.rs/crate/pyo3/0.29.0) |
| JAX、Optax、NumPy | JAX 和 Optax 主体为 Apache-2.0。NumPy 主体为 BSD-3-Clause，实际发行包含其他条款 | RL 安装时由 pip 解析和下载。启用 CUDA 时还需按实际选择的 GPU 软件包核对相应条款 | [JAX](https://pypi.org/project/jax/), [Optax](https://github.com/google-deepmind/optax/blob/main/LICENSE), [NumPy](https://github.com/numpy/numpy/blob/main/LICENSE.txt) |
| Matplotlib、Pillow、Tornado | 分别为 Matplotlib 自有许可及随附声明、MIT-CMU、Apache-2.0 | 由 pip 安装，用于绘图、图像处理和 WebAgg | [Matplotlib](https://matplotlib.org/stable/project/license.html), [Pillow](https://github.com/python-pillow/Pillow/blob/main/LICENSE), [Tornado](https://pypi.org/project/tornado/) |
| tomli、pytest、setuptools、wheel | 各项目主体使用 MIT | tomli 是 Python 3.11 以前的条件依赖，pytest 是开发依赖，setuptools 和 wheel 用于打包 | [tomli](https://pypi.org/project/tomli/), [pytest](https://pypi.org/project/pytest/), [setuptools](https://pypi.org/project/setuptools/), [wheel](https://pypi.org/project/wheel/) |

Docker 的 `python:3.11-slim` 基础镜像、Debian 系统库和构建工具、
Rust 工具链以及 CUDA 可选组件有各自的条款。上表以源码检出的直接依赖为主。
如分发构建产物，还须按该产物实际包含的依赖读取 Debian 包版权文件、
Python 发行包、Cargo 依赖以及 SDK 和工具链的随附声明。
[Python 基础镜像](https://hub.docker.com/_/python) ·
[Debian 版权资料](https://www.debian.org/legal/licenses/) ·
[Rust 工具链](https://www.rust-lang.org/policies/licenses)

机械文档引用 OpenSCAD（GPL-2.0-or-later，含 CGAL 链接例外）和 Bambu Studio
（GNU AGPL v3）作为外部工具。当前检出包含 SCAD 源文件与 STL 网格，工具自身的许可按各自
上游文件执行。[OpenSCAD](https://github.com/openscad/openscad/blob/master/COPYING) ·
[Bambu Studio](https://github.com/bambulab/BambuStudio/blob/master/LICENSE)

## 随附内容及待确认的权属

- `calibration_asset/target_apriltag_36h11_id1_10mm.svg` 和
  `calibration_asset/world_reference_apriltag_36h11_id0_80mm.svg` 随源码分发。
  SVG 的说明将图案标为来自 OpenCV 的 `DICT_APRILTAG_36h11`。OpenCV 字典
  文件声明适用 OpenCV 上游许可，AprilTag 上游代码声明 BSD-2-Clause。
  图案、排版及随项目重新分发 SVG 时适用的声明仍待确认。这两份 SVG 从根许可
  的声明范围中排除。[OpenCV 字典文件](https://github.com/opencv/opencv/blob/4.10.0/modules/objdetect/src/aruco/apriltag/predefined_dictionaries_apriltag.hpp) ·
  [AprilTag LICENSE](https://github.com/AprilRobotics/apriltag/blob/master/LICENSE.md)
- `mechanical/` 的 OpenSCAD 设计、导出的 STL 与打印文档和
  `calibration_asset/checkerboard_9x6_20mm.svg` 已随源码附带。当前树未找到这些
  文件独立的许可声明，也未确认全部设计输入的权属。这些素材的授权范围
  暂不纳入根许可。公开这些素材或依据设计制造、销售实物所涉及的权利须向
  相应权利人确认。设备、耗材和紧固件仅在文档中引用，并不作为仓库内容分发。
- 当前树包含训练代码以及空气动力模型占位实现，未追踪训练权重、策略
  checkpoint 或采集数据。单独发布这些产物时需要核查其数据来源及许可。

## 既有项目包声明

`fan_robot_app`、`fan_robot_hal`、`fan_robot_msg`、
`fan_robot_perception`、`fan_robot_perception_debug_tools` 和
`fan_robot_idl_interpreter` 的 `package.xml`，以及 IDL 解释器的
`fan_robot_idl_core` 和 `fan_robot_idl_python` Cargo 元数据，在加入
根许可之前均声明了 `Apache-2.0`。这些声明从各包引入时就存在，且其
历史没有可核验的文件将它们标记为占位。根许可排除上述包的既有许可范围，
原声明予以保留。发布前须由相应权利人确认这些声明的授权范围及是否应
随附 Apache-2.0 许可文件。Python RL 分发包已有单独的
`PolyForm-Noncommercial-1.0.0` 元数据，并在包目录附带根许可全文供
Python source distribution 和 wheel 使用。
