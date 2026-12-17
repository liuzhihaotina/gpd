# `config_file.h` 逐行解读

- 头文件：[include/gpd/util/config_file.h](../../include/gpd/util/config_file.h)
- 对应实现：[src/gpd/util/config_file.cpp](../../src/gpd/util/config_file.cpp)
- 实现解读：[config_file.cpp 逐行解读](./config_file.cpp逐行解读.md)
- 配置实例：[eigen_params.cfg 逐行解读](./eigen_params.cfg逐行解读.md)

> 行号按当前 `include/gpd/util/config_file.h` 记录。源码调整后，优先按类名和函数名定位。

## 1. 文件职责

该头文件声明 `gpd::util::ConfigFile`。类负责把 `.cfg` 文本解析成内存键值表，并提供三类读取接口：

```text
配置文件文本
  -> ExtractKeys()
  -> map<string, string>
  -> 标量 / 字符串 / double 向量 / int 向量
```

它是轻量配置解析器，不是完整 INI、YAML 或 JSON 解析器。支持格式主要是：

```cfg
key = value
# comment
```

## 2. 第 1～30 行：BSD 许可证

```cpp
/*
 * Software License Agreement (BSD License)
 * ...
 */
```

第 1～30 行是版权和 BSD 许可声明，不参与编译逻辑。复用、修改、二进制分发时需要保留许可证要求的版权、条件和免责声明。

## 3. 第 32～33、173 行：头文件保护

```cpp
#ifndef CONFIG_FILE_H_
#define CONFIG_FILE_H_
```

第一次包含时，`CONFIG_FILE_H_` 尚未定义，预处理器进入文件并定义该宏。再次包含同一文件时，内容被跳过，避免类重复声明。

文件末尾：

```cpp
#endif /* CONFIG_FILE_H_ */
```

关闭条件编译区。

## 4. 第 35～41 行：标准库依赖

```cpp
#include <fstream>
#include <iostream>
#include <map>
#include <sstream>
#include <string>
#include <typeinfo>
#include <vector>
```

逐项作用：

| 头文件 | 本类用途 |
|---|---|
| `<fstream>` | `std::ifstream` 打开配置文件 |
| `<iostream>` | `std::cout` 输出解析错误 |
| `<map>` | `std::map<std::string, std::string>` 保存键值 |
| `<sstream>` | 字符串与标量/向量之间转换 |
| `<string>` | 文件名、键和值 |
| `<typeinfo>` | 转换失败时通过 `typeid(T).name()` 输出目标类型 |
| `<vector>` | 返回 `double`、`int` 向量 |

模板函数定义在头文件中，所需依赖也必须在头文件可见。

## 5. 第 43～44、170～171 行：命名空间

```cpp
namespace gpd {
namespace util {
```

`ConfigFile` 完整类型名是：

```cpp
gpd::util::ConfigFile
```

文件末尾按相反顺序关闭：

```cpp
}  // namespace util
}  // namespace gpd
```

`util` 表示这是 GPD 内部通用工具类。

## 6. 第 46～54 行：Doxygen 注释和类声明

```cpp
/**
 * \brief Configuration file
 *
 * Reads parameters from a configuration file (`*.cfg`). The configuration file
 * is a key-value storage.
 */
class ConfigFile {
```

注释说明类把配置文件当成键值存储。没有分节、嵌套对象、数组语法或类型元数据；所有值先保存为字符串，需要时再转换。

`class` 默认访问权限为 `private`，后续第 55 行显式进入 `public` 区域。

## 7. public 接口（第 55～143 行）

### 7.1 第 56～60 行：构造函数声明

```cpp
/**
 * \brief Constructor.
 * \param fName the location of the configuration file
 */
ConfigFile(const std::string &fName);
```

- 参数是配置文件路径。
- `const std::string &` 避免复制调用方参数，并禁止函数修改调用方字符串。
- 构造函数只保存路径，不会自动打开或解析文件。
- 调用方还必须显式调用 `ExtractKeys()`。

对应实现：`src/gpd/util/config_file.cpp` 第 106 行。

典型用法：

```cpp
util::ConfigFile config_file(config_filename);
config_file.ExtractKeys();
int num_threads = config_file.getValueOfKey<int>("num_threads", 1);
```

### 7.2 第 62～66 行：解析全部键

```cpp
/**
 * \brief Extract all keys.
 * \return `false` if the configuration file cannot be found, `true` otherwise
 */
bool ExtractKeys();
```

作用：

1. 打开构造函数保存的文件路径。
2. 逐行读取。
3. 删除注释。
4. 跳过空行。
5. 抽取键和值。
6. 写入内部 `contents`。

返回值只直接表示文件是否成功打开。当前实现遇到格式错误时会打印信息，但通常仍在最后返回 `true`。

命名使用大写开头 `ExtractKeys`，与类中其他小写开头方法风格不一致，但调用时必须使用源码中的准确名称。

对应实现：`config_file.cpp` 第 76～104 行。

### 7.3 第 68～73 行：检查键是否存在

```cpp
/**
 * \brief Check if a key exists.
 * \param key the key
 * \return `false` if the configuration file cannot be found, `true` otherwise
 */
bool keyExists(const std::string &key) const;
```

实际行为：在内部 `contents` map 中查找键。

```cpp
return contents.find(key) != contents.end();
```

- 存在返回 `true`，不存在返回 `false`。
- 尾部 `const` 表示不修改 `ConfigFile` 对象。
- 注释中的返回值描述不准确：它检查键是否存在，不检查配置文件能否找到。

对应实现：`config_file.cpp` 第 108～110 行。

### 7.4 第 75～87 行：读取标量模板

```cpp
template <typename ValueType>
ValueType getValueOfKey(const std::string &key,
                        ValueType const &defaultValue) const {
  if (!keyExists(key)) return defaultValue;

  return string_to_T<ValueType>(contents.find(key)->second);
}
```

这是定义在头文件中的函数模板。编译器在调用点按类型实例化，例如：

```cpp
config_file.getValueOfKey<int>("num_threads", 1);
config_file.getValueOfKey<double>("voxel_size", 0.003);
config_file.getValueOfKey<bool>("voxelize", true);
```

逐行行为：

1. `template <typename ValueType>`：把目标类型作为模板参数。
2. 接收键和同类型默认值。
3. `keyExists(key)` 为假时立即返回默认值。
4. 键存在时，从 `contents` 找到原始字符串。
5. 调用 `string_to_T<ValueType>()` 转成目标类型。

重要语义：

- 默认值只在**键不存在**时使用。
- 键存在但值格式错误时，不会回退到默认值。
- `bool` 使用流提取且没有 `std::boolalpha`，稳定格式是 `0` 或 `1`；`true`、`false` 文本通常无法按当前代码解析。
- 字符串应优先使用专门的 `getValueOfKeyAsString()`，否则流提取只读取第一个空白分隔词。

### 7.5 第 89～96 行：读取完整字符串

```cpp
std::string getValueOfKeyAsString(const std::string &key,
                                  const std::string &defaultValue);
```

- 键存在时返回 map 中保存的完整值字符串。
- 键不存在时返回 `defaultValue`。
- 不执行数值转换。
- 能保留值中的内部空格，例如 `-1 1 -1 1 -1 1`。
- 当前声明没有尾部 `const`，尽管实现只读取成员状态。

对应实现：`config_file.cpp` 第 112～119 行。

### 7.6 第 98～105 行：读取 `double` 向量

```cpp
std::vector<double> getValueOfKeyAsStdVectorDouble(
    const std::string &key, const std::string &defaultValue);
```

处理链：

```text
键存在？
  -> 是：取得原始字符串
  -> 否：使用默认字符串
  -> stringToDouble()
  -> vector<double>
```

适用配置：

```cfg
workspace = -1 1 -1 1 -1 1
camera_position = 0 0 0
```

解析器只读取能转换的连续数字，不验证元素数量。调用方直接访问 `workspace[5]` 或 `camera_position[2]` 前，必须保证配置提供足够元素。

对应实现：`config_file.cpp` 第 121～128 行。

### 7.7 第 107～114 行：读取 `int` 向量

```cpp
std::vector<int> getValueOfKeyAsStdVectorInt(const std::string &key,
                                             const std::string &defaultValue);
```

适用配置：

```cfg
hand_axes = 2
hand_axes = 0 2
```

对应实现先调用 `stringToInt()`。该函数内部实际使用 `double v` 读取，然后 `push_back(v)` 隐式转换为 `int`。因此 `2.9` 会被读成 double 后窄化为整数 `2`，而不是直接拒绝非整数文本。

对应实现：`config_file.cpp` 第 130～137、154～167 行。

### 7.8 第 116～127 行：任意类型转字符串

```cpp
template <typename T>
std::string T_to_string(T const &val) const {
  std::ostringstream ostr;
  ostr << val;

  return ostr.str();
}
```

逐行行为：

1. 创建输出字符串流 `ostr`。
2. 用 `operator<<` 把 `val` 写入流。
3. 返回生成的字符串。

当前 `.cpp` 用它把配置文件行号 `size_t` 转成字符串，以拼接错误信息：

```cpp
T_to_string(lineNo)
```

模板定义必须留在头文件中，除非显式实例化所有可能类型。

Doxygen 注释写 `\param value`，实际参数名是 `val`；这是注释与签名的小偏差。

### 7.9 第 129～143 行：字符串转任意类型

```cpp
template <typename T>
T string_to_T(std::string const &val) const {
  std::istringstream istr(val);
  T returnVal;
  if (!(istr >> returnVal))
    std::cout << "CFG: Not a valid " + (std::string) typeid(T).name() +
                     " received!\n";

  return returnVal;
}
```

逐行行为：

1. 用输入字符串创建 `std::istringstream`。
2. 声明目标类型变量 `returnVal`。
3. 用 `operator>>` 尝试转换。
4. 转换失败时输出目标类型名称。
5. 返回 `returnVal`。

**关键风险：** `T returnVal;` 没有值初始化。若 `T` 是 `int`、`double`、`bool` 等基础类型且转换失败，`returnVal` 可能保持未初始化状态；返回它会产生未定义或不可预测行为。这里不会自动返回 `getValueOfKey()` 收到的默认值。

其他行为：

- 数值后有额外文本时，流可能先成功读取数值，例如 `12abc` 可能得到 `12`，剩余内容不检查。
- `typeid(T).name()` 输出常由编译器决定，可能是 `i`、`d` 等实现相关名称，不一定是友好类型名。
- 没有抛出异常；错误只写到标准输出。

Doxygen 注释同样写 `\param value`，实际参数名是 `val`。

## 8. private 解析辅助函数（第 145～164 行）

这些函数只供 `ConfigFile` 内部使用。外部调用方不能直接调用。

### 8.1 第 146 行：删除注释

```cpp
void removeComment(std::string &line) const;
```

- 接收可变字符串引用。
- 找到第一个 `#` 后，删除该位置到行尾。
- `const` 表示不修改 `ConfigFile` 成员。
- 不支持引号转义；值中出现 `#` 也会被当作注释起点。

实现：`config_file.cpp` 第 6～10 行。

### 8.2 第 148 行：判断纯空格行

```cpp
bool onlyWhitespace(const std::string &line) const;
```

当前实现只检查普通空格 `' '`，不把制表符 `\t`、回车等其他空白字符纳入判断。

实现：`config_file.cpp` 第 12～14 行。

### 8.3 第 150 行：检查行格式

```cpp
bool validLine(const std::string &line) const;
```

目标是检查：

- 去掉前导空格/制表符后，不能以 `=` 开头。
- `=` 后至少存在一个非普通空格字符。

它不完整验证键名、重复分隔符、尾部文本或数值类型。实现：`config_file.cpp` 第 16～30 行。

### 8.4 第 152～153 行：抽取键

```cpp
void extractKey(std::string &key, size_t const &sepPos,
                const std::string &line) const;
```

- `key` 是输出引用。
- `sepPos` 是 `=` 位置。
- `line` 是预处理后的输入行。
- 截取 `=` 前内容，再从第一个空格或制表符处截断。

实现：`config_file.cpp` 第 32～38 行。

### 8.5 第 155～156 行：抽取值

```cpp
void extractValue(std::string &value, size_t const &sepPos,
                  const std::string &line) const;
```

截取 `=` 后内容，并删除值两端的空格与制表符。值中间的空格保留，所以可以解析向量。

实现：`config_file.cpp` 第 40～45 行。

### 8.6 第 158 行：写入键值表

```cpp
void extractContents(const std::string &line);
```

- 删除行首空格和制表符。
- 定位 `=`。
- 调用 `extractKey()` 和 `extractValue()`。
- 键不存在时写入 `contents`。
- 重复键只打印错误，不覆盖首值。

实现：`config_file.cpp` 第 47～61 行。

### 8.7 第 160 行：解析单行

```cpp
void parseLine(const std::string &line, size_t const lineNo);
```

- 检查是否存在 `=`。
- 调用 `validLine()`。
- 输出包含真实文件行号的错误。
- 最后调用 `extractContents()`。

当前实现报告错误后不 `return`，仍继续抽取。这是理解异常配置行为的关键。

实现：`config_file.cpp` 第 63～74 行。

### 8.8 第 162 行：字符串转 `double` 向量

```cpp
std::vector<double> stringToDouble(const std::string &str);
```

按流提取循环读取所有连续数字。遇到首个不可转换 token 时停止，并返回已经成功读取的前缀。

实现：`config_file.cpp` 第 139～152 行。

### 8.9 第 164 行：字符串转 `int` 向量

```cpp
std::vector<int> stringToInt(const std::string &str);
```

名称表示整数向量，但内部临时变量是 `double`，再隐式转换成 `int`。

实现：`config_file.cpp` 第 154～167 行。

## 9. 第 166～167 行：成员变量

```cpp
std::map<std::string, std::string> contents;
std::string fName;
```

### `contents`

保存解析结果：

```text
键 string -> 原始值 string
```

选择 `std::map` 的影响：

- 键唯一。
- 查找复杂度通常为 `O(log n)`。
- 存储按键排序，不保留配置文件原始顺序。
- 重复键无法同时保存。

### `fName`

保存构造函数传入的文件路径。`ExtractKeys()` 打开它。

两个字段都是 `private`，调用方只能通过公开读取接口访问。

## 10. 接口与实现映射

| 头文件声明 | 实现位置 | 作用 |
|---|---|---|
| `ConfigFile(...)` | `config_file.cpp:106` | 保存文件路径 |
| `ExtractKeys()` | `config_file.cpp:76` | 打开并逐行解析 |
| `keyExists()` | `config_file.cpp:108` | 查询 map |
| `getValueOfKey<T>()` | 头文件第 81～87 行 | 标量读取和转换 |
| `getValueOfKeyAsString()` | `config_file.cpp:112` | 完整字符串读取 |
| `getValueOfKeyAsStdVectorDouble()` | `config_file.cpp:121` | `double` 向量读取 |
| `getValueOfKeyAsStdVectorInt()` | `config_file.cpp:130` | `int` 向量读取 |
| `T_to_string<T>()` | 头文件第 121～127 行 | 任意可输出类型转字符串 |
| `string_to_T<T>()` | 头文件第 134～143 行 | 字符串转标量 |
| private 辅助函数 | `config_file.cpp:6～167` | 行清理、抽取和向量转换 |

## 11. 生命周期和调用顺序

正确顺序：

```cpp
util::ConfigFile config(path);  // 只保存 path
if (!config.ExtractKeys()) {    // 真正打开并解析
  // 处理文件不存在
}
int value = config.getValueOfKey<int>("key", 10);
```

如果省略 `ExtractKeys()`，`contents` 保持空 map，所有读取都会走调用点提供的默认值。

当前类没有公开重新设置 `fName` 或清空 `contents` 的接口。对同一个对象重复调用 `ExtractKeys()` 时，已有键不会清空，第二次解析会把相同键视为重复键并保留第一次结果。

## 12. 头文件层面的重要注意点

- 构造函数不自动解析，必须调用 `ExtractKeys()`。
- `ExtractKeys()` 的返回值只可靠表示文件打开成功，不代表所有行格式正确。
- 标量转换失败不会回退默认值，基础类型结果可能未初始化。
- `getValueOfKeyAsString()` 和两个向量 getter 可以声明为 `const`，但当前接口没有这样做。
- `keyExists()` 注释描述错误；真实含义是 map 中是否有该键。
- 模板函数必须在头文件可见，这是它们没有放进 `.cpp` 的原因。
- `contents` 只保存字符串；参数类型由每个调用点决定。
- 配置文件路径没有基于配置文件目录自动归一化。

本文只解释当前声明和行为，不修改解析器。
