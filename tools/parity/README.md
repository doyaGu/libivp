# tools/parity — 与原版 IVP 的逐位对照

每次运行都让 libivp 和原版使用同一 Qhull 后端、关闭 x87 模拟，并在原版
Release（`-ffp-contract=off`）和 Debug（定义 `DEBUG`，不定义 `NDEBUG`）下分别对照。
下表是标准步数下逐位一致的场景数。两个构建类型各自都必须满足这份契约。

| Qhull 后端 | 参考模式 | 主线 | 主线 + 编辑局部性 | 主线精确差异清单 |
|---|---:|---:|---:|---|
| 内置 Ipion（默认） | 49/49 | 26/49 | 10/49 | [23 项](mainline_expected_differences.txt) |
| 可重入 8.0.2 `libqhull_r` | 49/49 | 25/49 | 10/49 | [24 项](mainline_reentrant_expected_differences.txt) |

参考模式使用 `IVP_STABLE_INTERNAL_STATE=OFF`。主线开启稳定内部状态，
并按后端逐场景核对清单，新增或缺失任何一项都失败。再开启 `IVP_EDIT_LOCALITY`
时，两端都精确核对[同一份 39 项清单](edit_locality_expected_differences.txt)。
Debug 主线另行核对 [JSONL 相同、仅调试文本不同的清单](mainline_debug_text_differences.txt)，
目前两个后端均为空。

两份主线清单只差 `fast_impacts`。用 CI 固定的原版复测 `efa5287` 时，内置后端已逐位
一致，可重入后端仍从第 10 帧分叉。主线按输入计算 Qhull 舍入阈值，原版使用固定值。
在可重入后端，这会改变倾斜板的面顺序，进而改变最小距离搜索的起始边。
因此该场景只登记在可重入主线清单中，两个后端的编辑局部性清单均包含它。

## 准备

原版引擎和 runner 都在 `https://github.com/doyaGu/ivp` 的 `master` 上；
对照固定为 `8edf734`。
脚本通过 `common.sh` 的 `PARITY_X87_CMAKE_OPTIONS` 在两端关闭 x87 模拟，Qhull 按
`PARITY_REENTRANT_QHULL`（默认 `OFF`）与 libivp 一致。需要克隆到与
本仓库同级的 `../ivp`：

```bash
git clone https://github.com/doyaGu/ivp.git ../ivp
git -C ../ivp checkout 8edf734
```

放在别处时用 `IVP_REF_SRC` 指定路径。构建原版需要 C++17 编译器，比较脚本需要 python3。

## 一键检查

```bash
tools/parity/check.sh                      # 内置，Release + Debug
tools/parity/check.sh --reentrant-qhull    # 可重入，Release + Debug
tools/parity/check.sh --release
tools/parity/check.sh --debug
tools/parity/check.sh --sweep "0.016666666666666666:900 0.0125:1200"   # 另加步长扫描（release）
```

退出码为 0 表示所选检查均通过。内置后端默认使用 `build/parity`，可重入后端使用
`build/parity_reentrant`。各自的 `out/{release,debug}_{reference,mainline,locality}.txt`
记录逐场景结果。步长扫描只比较参考模式和主线，写入 `out/sweep_*/{reference,mainline}.txt`。

macOS arm64 CI 在同一台机器上分别运行 `tools/run_verification.py --suite parity` 和
`--suite parity-reentrant`，核对后端标识、两个构建的三组结果、三个构建域各一次的 `grid_terrain` 断言基准结果和最终成功标记。
`verification-parity` 产物包含两份验证 JSON 和两个后端的逐场景报告。

各项检查比较的内容：

| 检查 | 比较内容 |
|---|---|
| release | 三个构建域各自的 JSONL 帧（pos、quat、lin_vel、ang_vel 逐位）、stdout 中的非 JSON 行、stderr、退出码 |
| debug | 三个构建域各自的 JSONL 帧、调试输出文本、stderr 中 `ASSERTION FAILURE: <expr>` 报告序列、退出码 |
| sweep | 两个构建域中每个场景在给定步长和步数下的 JSONL 帧；主线差异必须是所选后端登记集合的子集，因为不同步数可能尚未到达首个分叉 |

每个场景的两次运行都必须正常退出并写齐所需文件。比较器检查从第 0 帧到指定
步数的连续记录、有限的运动数据，以及两端的场景编号、步长和逐帧对象身份。
对象的 `id` 必须是整数，`type` 必须是字符串。位置和速度必须恰有 `x,y,z`，
四元数必须恰有 `x,y,z,w`。JSON 键不得重复。逐位比较区分运动分量的正零与
负零，包括 runner 用 `%g` 输出的 `-0`。发现轨迹分叉后仍校验后续帧的结构。
任何字段中出现非法 JSON 常量 `NaN`、`Infinity` 或 `-Infinity` 都会使检查失败，
包括不参与轨迹比较的 `energy` 字段。
缺帧、损坏的 JSONL 和非零退出码都直接失败，即使两端以相同方式失败。

清单只登记有效轨迹的差异。轨迹分叉时，报告保留随轨迹变化的 stdout 文本差异。
Release 的 stderr 和 Debug 的断言序列始终独立检查。断言按出现顺序逐条比较，
保留重复次数。文件齐全、退出码正常且 JSONL 有效时，诊断不一致会报
`UNEXPECTED_DIAGNOSTIC` 并使检查失败，即使场景在清单中。

### `grid_terrain` 的 Debug 断言基准

标准运行中，另外 48 个场景直接与原版逐条对照。`grid_terrain` 在标准步长
1/180 秒、480 步时使用[独立的断言基准](grid_terrain_debug_assertions.py)。
除场景清单外，比较器还检查两端 JSONL 的全部 481 帧，每帧的 `scenario` 必须
为 203，`dt` 必须等于双精度的 1/180。两端元数据同时出错也不能使用该基准。
每次比较都分别检查 C++ runner 和当前构建域，两个 Qhull 后端共用以下序列。

| 构建域 | C++ runner | libivp |
|---|---:|---:|
| `reference` | 20,576 | 20,576 |
| `mainline` | 20,576 | 20,659 |
| `locality` | 20,576 | 20,695 |

表中每一项表示同一行 `ASSERTION FAILURE: (intp(res) & 15) == 0`
连续重复的次数。比较器逐条校验整行内容（含换行），再核对次数。源文件名和行号
不参与比较。任一侧增加、遗漏或替换报告都失败，即使两端同时发生相同变化。
即使 JSONL 无效，比较器仍会检查断言序列。两者同时出错时，报告保留
`status:UNEXPECTED_JSON`，并用 `asserts:DIFF(...)` 显示断言差异。
只有 JSONL 有效且断言匹配时才显示 `asserts:BASELINE(cpp=20576,mainline=20659)` 等成功标记。
轨迹差异清单、退出码、帧完整性、文本和 Release stderr 仍各自检查。

原版 `8edf734` 中，网格点数组紧跟在 81 个四字节单元之后，点地址模 16 为 4。
`give_object_coords` 的缓存点重载仍检查 16 字节对齐。主线与编辑局部性的运动轨迹
发生分叉后，网格点访问次数随碰撞查询发生变化。复测 `efa5287` 与当前版本时，
两个后端均得到表中序列。主线在第 281 步首次多出四条报告，编辑局部性在第 97 步
首次少三条。基准锁定整个场景的断言序列，不检查报告发生的具体帧。

`check.sh` 为 Debug 比较明确传入 `--asserts --assert-policy <构建域>`。
单独使用 `--asserts` 仍直接比较两端序列。`--assert-policy` 不能用于 `--steps`
或 `--allow-differences`。主线和编辑局部性还须传入对应的 `--expect-differences`
清单。若原版或场景变更，先复查两端的首次分叉、表达式和调用路径，再单独评审
基准变更。验证脚本不会从本次运行的输出生成基准。

## 环境变量

| 变量 | 默认值 | 作用 |
|---|---|---|
| `IVP_REF_SRC` | `../ivp` | 原版源码 |
| `PARITY_REENTRANT_QHULL` | `OFF` | `ON` 与 `--reentrant-qhull` 等效 |
| `IVP_PARITY_DIR` | 按后端选择 | 覆盖构建和输出目录，两个后端请分开指定 |
| `IVP_JOBS` | 8 | 并行数 |
| `SCENARIOS` | 全部 | 以空格分隔的场景子集 |

## 单独使用的脚本

| 脚本 | 用途 |
|---|---|
| `build_reference.sh [release\|debug\|fma]` | 构建原版库（CMake）和 runner，输出 `build/parity/ref_<flavor>/runner/legacy_runner` |
| `run_scenarios.sh <ref\|lib> <binary> <out_dir> [dt steps]` | 运行全部场景，写出 `<scenario>.{jsonl,out,err,rc}` |
| `compare.sh [--steps N] [--text] [--stderr] [--asserts [--assert-policy policy]] [--expect-differences file\|--allow-differences file] <ref_dir> <lib_dir>` | 逐场景比较；可要求差异集合等于或包含于清单 |
| `cmp_jsonl.py <ref.jsonl> <lib.jsonl> [steps] [--grid-debug]` | 逐位比较两个 JSONL，给出第一个不同的帧。可选标志校验标准网格场景的编号与步长 |
| `build_override_runner.sh <release\|debug> <out_dir> <file.cxx>...` | 用插桩后的原版源文件替换库中的同名对象，链接新的 runner |

两种场景程序的运行方式：

- `run_scenarios.sh ref` 运行原版 runner 时忽略 SIGINT，所以失败的原版断言只打印、不终止。
- `run_scenarios.sh lib` 运行 libivp 的 `test_scenarios` 时加 `--assert-continue`，失败的断言以原版的格式打印并继续。

## 定位一个差异

1. **找第一个不同的帧：**用 `compare.sh` 或 `cmp_jsonl.py`。
2. **给原版插桩：**复制相关的原版 `.cxx`，加 `fprintf(stderr, "%a ...", value)` 探针，再运行
   `tools/parity/build_override_runner.sh release /tmp/ovr copy.cxx`。
   覆盖文件按原版库对象的编译选项编译，所以其余部分仍然逐位相同。
3. **给 libivp 插桩：**在对应位置加相同的探针，运行
   `build/parity/lib_reference_release/test_scenarios --scenario X --steps N --dt D --output x.jsonl`
   （或用 `lib_mainline_release` 检查主线路径）。
4. **逐值比较：**比较两边的 stderr，找出第一个不同的值。用完后删除所有探针。

最常见的原因是表达式的求值类型（float 还是 double）与原版不一致：每个表达式
都要按原版的类型求值，float 与 float 运算仍是 float，`IVP_FLOAT op= IVP_DOUBLE`
先按 double 计算再舍入一次。

## 注意

- **runner 的位置：**原版 runner 不能和 libivp 的 `test_scenarios` 放在同一目录，否则它会改为调用后者
  （`main.cxx` 中的 `run_c17_test_scenarios`）。本目录的脚本把两者分开放置。
- **与 regen_reference.sh 的关系：**`tools/regen_reference.sh` 生成的是仓库里的参考数据（`tools/testdata`，strict release）。
  这里的脚本只在各自的构建目录下生成临时输出，不改动仓库内容。
- **平台：**逐位一致在 macOS arm64 上验证过。覆盖文件的编译选项（`-DAPPLE -DUNIX`）定义在 `common.sh` 中，
  其它平台需要按原版 CMake 生成的选项调整。
