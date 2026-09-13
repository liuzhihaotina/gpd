# `config_file.cpp` 逐行解读

- 源文件：[src/gpd/util/config_file.cpp](../../src/gpd/util/config_file.cpp)
- 对应头文件：[include/gpd/util/config_file.h](../../include/gpd/util/config_file.h)
- 声明解读：[config_file.h 逐行解读](./config_file.h逐行解读.md)
- 配置实例：[eigen_params.cfg 逐行解读](./eigen_params.cfg逐行解读.md)

> 行号按当前 `src/gpd/util/config_file.cpp` 记录。源码调整后，优先按函数名定位。

## 1. 文件职责

本文件实现 `gpd::util::ConfigFile` 的非模板函数。主要流程：

```text
打开文件
  -> getline 逐行读取
  -> 跳过空行
  -> 删除 # 注释
  -> 跳过纯空格行
  -> 检查格式
  -> 按 = 拆分 key/value
  -> 存入 map<string, string>
  -> getter 按需要转换类型
```

`getValueOfKey<T>()`、`T_to_string<T>()` 和 `string_to_T<T>()` 是模板，定义在 `config_file.h`，不在本文件中。

## 2. 第 1 行：包含对应头文件

```cpp
#include <gpd/util/config_file.h>
```

加载 `ConfigFile` 类声明以及实现所需标准库依赖。实现签名必须与头文件声明一致。

使用尖括号表示构建系统从 include 搜索路径找到：

```text
include/gpd/util/config_file.h
```

## 3. 第 3～4、169～170 行：命名空间

```cpp
namespace gpd {
namespace util {
```

所有实现属于 `gpd::util::ConfigFile`。文件末尾关闭命名空间：

```cpp
}  // namespace util
}  // namespace gpd
```

如果缺少这些命名空间，`ConfigFile::...` 会被当作其他作用域中的类型实现，无法对应头文件声明。

## 4. `removeComment()`（第 6～10 行）

完整源码：

```cpp
void ConfigFile::removeComment(std::string &line) const {
  if (line.find('#') != line.npos) {
    line.erase(line.find('#'));
  }
}
```

### 第 6 行：函数签名

```cpp
void ConfigFile::removeComment(std::string &line) const {
```

- `void`：没有返回值。
- `std::string &line`：直接修改调用方传入的行副本。
- 尾部 `const`：不修改 `ConfigFile` 成员。
- 该函数是 private，只能被类内部调用。

### 第 7 行：查找 `#`

```cpp
if (line.find('#') != line.npos) {
```

`std::string::find('#')` 返回第一个 `#` 的位置。未找到时返回 `npos`。

这里通过实例 `line.npos` 访问静态常量；更常见写法是 `std::string::npos`，行为等价。

### 第 8 行：删除注释

```cpp
line.erase(line.find('#'));
```

再次查找 `#`，从该位置删除到字符串结尾。

示例：

```text
输入：voxelize = 1 # enable downsampling
输出：voxelize = 1
```

边界行为：

- 行首是 `#`：整行变为空字符串。
- 值中包含 `#`：同样从此处截断。
- 不支持引号或转义，因此 `path = abc#def` 最终值只剩 `abc`。

### 第 9～10 行：关闭分支和函数

没有额外逻辑。

## 5. `onlyWhitespace()`（第 12～14 行）

```cpp
bool ConfigFile::onlyWhitespace(const std::string &line) const {
  return (line.find_first_not_of(' ') == line.npos);
}
```

### 第 12 行：函数签名

接收只读字符串引用，返回是否只有空格。尾部 `const` 表示不修改对象。

### 第 13 行：寻找第一个非空格字符

```cpp
line.find_first_not_of(' ')
```

这里只把普通 ASCII 空格 `' '` 当作空白：

- `"    "`：返回 `true`。
- `""`：也返回 `true`，但 `ExtractKeys()` 已提前处理原始空行。
- `"\t"`：返回 `false`，因为制表符不是普通空格。
- `" \t "`：返回 `false`。

**源码现状风险：** 仅含制表符的行不会被当作纯空白，随后可能进入 `parseLine()`。更稳健写法通常会同时检查空格、制表符、回车等空白字符。

### 第 14 行：关闭函数

无额外逻辑。

## 6. `validLine()`（第 16～30 行）

```cpp
bool ConfigFile::validLine(const std::string &line) const {
  std::string temp = line;
  temp.erase(0, temp.find_first_not_of("\t "));
  if (temp[0] == '=') {
    return false;
  }

  for (size_t i = temp.find('=') + 1; i < temp.length(); i++) {
    if (temp[i] != ' ') {
      return true;
    }
  }

  return false;
}
```

目标：粗略检查一行是否有非空键和非空值。

### 第 16 行：函数签名

```cpp
bool ConfigFile::validLine(const std::string &line) const {
```

输入只读；返回格式是否看起来有效。

### 第 17 行：复制输入

```cpp
std::string temp = line;
```

后面需要删除前导字符，故先复制，避免修改原始 `line`。

### 第 18 行：删除前导空格和制表符

```cpp
temp.erase(0, temp.find_first_not_of("\t "));
```

找到第一个既不是 `\t` 也不是空格的字符，并删除之前内容。

示例：

```text
"  key = value" -> "key = value"
```

如果字符串全由空格/制表符组成，`find_first_not_of()` 返回 `npos`。`erase(0, npos)` 会删除到末尾，得到空字符串。

### 第 19～21 行：拒绝空键

```cpp
if (temp[0] == '=') {
  return false;
}
```

去掉前导空白后若首字符就是 `=`，说明左侧没有键。

**源码现状风险：** `temp` 可能为空，仍访问 `temp[0]`。只含制表符的行可走到这里，造成越界访问，行为未定义。

### 第 23 行：从 `=` 后开始扫描

```cpp
for (size_t i = temp.find('=') + 1; i < temp.length(); i++) {
```

若找到 `=`，从其后一位开始检查值。

若没有找到 `=`：

- `temp.find('=')` 返回 `npos`。
- `npos + 1` 对无符号 `size_t` 会回绕为 0。
- 循环于是从行首扫描，而不是安全失败。

`parseLine()` 虽会先打印“找不到分隔符”，但不会提前返回，所以这个边界行为真实存在。

### 第 24～26 行：找到非普通空格即有效

```cpp
if (temp[i] != ' ') {
  return true;
}
```

只要 `=` 后存在一个不是普通空格的字符，就返回 `true`。

这意味着：

- 制表符会被视为有效值字符。
- 第二个 `=` 也会被视为有效值字符。
- 不检查键和值是否符合业务类型。

### 第 29 行：扫描结束仍无值

```cpp
return false;
```

例如 `key =    ` 返回 `false`。

## 7. `extractKey()`（第 32～38 行）

```cpp
void ConfigFile::extractKey(std::string &key, size_t const &sepPos,
                            const std::string &line) const {
  key = line.substr(0, sepPos);
  if (key.find('\t') != line.npos || key.find(' ') != line.npos) {
    key.erase(key.find_first_of("\t "));
  }
}
```

### 第 32～33 行：函数参数

- `key`：输出参数，函数写入解析结果。
- `sepPos`：分隔符 `=` 的索引。
- `line`：已经去除前导空白的行。
- 尾部 `const`：不修改类成员。

### 第 34 行：截取等号左侧

```cpp
key = line.substr(0, sepPos);
```

示例：

```text
line = "voxel_size = 0.003"
key  = "voxel_size "
```

若 `sepPos == npos`，`substr(0, npos)` 返回整行。

### 第 35 行：检查键中空白

```cpp
if (key.find('\t') != line.npos || key.find(' ') != line.npos) {
```

检查键中是否出现制表符或普通空格。

右侧比较使用 `line.npos` 而不是 `key.npos`；两者都是 `std::string::npos`，结果等价，但可读性较弱。

### 第 36 行：从首个空白处截断

```cpp
key.erase(key.find_first_of("\t "));
```

- `"voxel_size "` 变成 `"voxel_size"`。
- `"bad key"` 变成 `"bad"`，而不是报告键名包含空格。

因此解析器不允许键本身含空白，并会静默截断。

## 8. `extractValue()`（第 40～45 行）

```cpp
void ConfigFile::extractValue(std::string &value, size_t const &sepPos,
                              const std::string &line) const {
  value = line.substr(sepPos + 1);
  value.erase(0, value.find_first_not_of("\t "));
  value.erase(value.find_last_not_of("\t ") + 1);
}
```

### 第 40～41 行：函数参数

`value` 是输出引用；`sepPos` 是 `=` 位置；`line` 是输入行。

### 第 42 行：截取等号右侧

```cpp
value = line.substr(sepPos + 1);
```

正常示例：

```text
"workspace = -1 1 -1 1 -1 1" -> " -1 1 -1 1 -1 1"
```

若 `sepPos == npos`，`npos + 1` 回绕为 0，结果会变成整行，而不是空值。

### 第 43 行：删除值前导空白

```cpp
value.erase(0, value.find_first_not_of("\t "));
```

删除空格和制表符，保留值中间空白。

### 第 44 行：删除值尾部空白

```cpp
value.erase(value.find_last_not_of("\t ") + 1);
```

找到最后一个非空白字符，在其后一位开始删除。

若值全为空白，`find_last_not_of()` 返回 `npos`，加 1 回绕为 0，最终 `erase(0)` 清空字符串。`validLine()` 应尝试挡住空值，但错误行仍会继续来到这里。

## 9. `extractContents()`（第 47～61 行）

```cpp
void ConfigFile::extractContents(const std::string &line) {
  std::string temp = line;
  temp.erase(0, temp.find_first_not_of("\t "));
  size_t sepPos = temp.find('=');

  std::string key, value;
  extractKey(key, sepPos, temp);
  extractValue(value, sepPos, temp);

  if (!keyExists(key)) {
    contents.insert(std::pair<std::string, std::string>(key, value));
  } else {
    std::cout << "CFG: Can only have unique key names!\n";
  }
}
```

### 第 47 行：函数签名

该函数会修改 `contents`，所以没有尾部 `const`。

### 第 48～50 行：清理行首并找分隔符

```cpp
std::string temp = line;
temp.erase(0, temp.find_first_not_of("\t "));
size_t sepPos = temp.find('=');
```

复制输入，删除前导空格/制表符，记录第一个 `=` 的位置。

### 第 52 行：创建输出变量

```cpp
std::string key, value;
```

默认构造为空字符串，供下两个函数填充。

### 第 53～54 行：抽取键和值

```cpp
extractKey(key, sepPos, temp);
extractValue(value, sepPos, temp);
```

按第一个 `=` 拆分。值中后续出现的 `=` 会被保留，例如：

```text
key = a=b
```

解析为键 `key`、值 `a=b`。

### 第 56～57 行：插入新键

```cpp
if (!keyExists(key)) {
  contents.insert(std::pair<std::string, std::string>(key, value));
```

键不存在时，构造一个键值 pair 并插入 `std::map`。

### 第 58～60 行：拒绝重复键

```cpp
} else {
  std::cout << "CFG: Can only have unique key names!\n";
}
```

重复键不会覆盖旧值，也不会终止解析。结果是“第一个值生效，后续重复值忽略”。错误信息没有包含键名或行号。

## 10. `parseLine()`（第 63～74 行）

```cpp
void ConfigFile::parseLine(const std::string &line, size_t const lineNo) {
  if (line.find('=') == line.npos) {
    std::cout << "CFG: Couldn't find separator on line: " +
                     T_to_string(lineNo) + "\n";
  }

  if (!validLine(line)) {
    std::cout << "CFG: Bad format for line: " + T_to_string(lineNo) + "\n";
  }

  extractContents(line);
}
```

### 第 63 行：函数签名

- `line`：去掉注释后的非空行。
- `lineNo`：原配置文件中的真实行号。
- 函数可能修改 `contents`，所以不是 `const`。

### 第 64～67 行：检查 `=`

```cpp
if (line.find('=') == line.npos) {
  std::cout << "CFG: Couldn't find separator on line: " +
                   T_to_string(lineNo) + "\n";
}
```

未找到 `=` 时输出错误。`T_to_string(lineNo)` 是头文件中的模板函数。

**关键行为：** 打印后没有 `return`。

### 第 69～71 行：检查粗略格式

```cpp
if (!validLine(line)) {
  std::cout << "CFG: Bad format for line: " + T_to_string(lineNo) + "\n";
}
```

格式无效时再次打印错误，仍不返回。

### 第 73 行：无论错误都继续抽取

```cpp
extractContents(line);
```

这是当前解析器最重要的异常路径：验证只报告问题，不阻止数据进入 `contents`。因此不能把 `ExtractKeys() == true` 理解为配置全部合法。

## 11. `ExtractKeys()`（第 76～104 行）

```cpp
bool ConfigFile::ExtractKeys() {
  std::ifstream file;
  file.open(fName.c_str());
  if (!file) {
    std::cout << "Config file " + fName + " could not be found!\n";
    return false;
  }
```

### 第 76 行：公开解析入口

实现头文件声明的 `ExtractKeys()`。

### 第 77～78 行：创建并打开文件流

```cpp
std::ifstream file;
file.open(fName.c_str());
```

- 创建输入文件流。
- 打开构造函数保存的 `fName`。
- `c_str()` 提供 C 风格路径字符串。
- 相对路径按进程当前工作目录解析。

### 第 79～82 行：处理打开失败

```cpp
if (!file) {
  std::cout << "Config file " + fName + " could not be found!\n";
  return false;
}
```

打不开文件时输出路径并返回 `false`。原因不一定只有“不存在”，也可能是权限、目录路径或其他 I/O 问题。

```cpp
  std::string line;
  size_t lineNo = 0;
```

### 第 84～85 行：初始化行缓存和行号

- `line` 保存每次 `getline` 结果。
- `lineNo` 从 0 开始，每成功读取一行后加 1。

```cpp
  while (std::getline(file, line)) {
    lineNo++;
    std::string temp = line;
```

### 第 86～88 行：逐行读取并复制

- `std::getline` 去掉换行符，把内容放入 `line`。
- `lineNo` 对应用户看到的 1 基行号。
- 复制到 `temp`，后续删除注释时保留原 `line`，虽然当前函数之后不再使用原值。

```cpp
    if (temp.empty()) {
      continue;
    }
```

### 第 90～92 行：跳过真正空行

只有长度为 0 的行在这里跳过。包含空格或制表符的行不算 `empty()`。

```cpp
    removeComment(temp);
    if (onlyWhitespace(temp)) {
      continue;
    }
```

### 第 94～97 行：删除注释，再跳过纯空格

- 完整注释行会在 `removeComment()` 后变为空字符串，然后被 `onlyWhitespace()` 跳过。
- 内联注释会被截断，保留注释前配置。
- 只有制表符的行不会被 `onlyWhitespace()` 跳过，这是已知边界缺陷。

```cpp
    parseLine(temp, lineNo);
  }
```

### 第 99～100 行：解析有效候选行

把清理后的行和原始行号交给 `parseLine()`。

```cpp
  file.close();
  return true;
}
```

### 第 102～104 行：关闭并报告成功

- 显式关闭文件；即使省略，`ifstream` 析构也会关闭。
- 只要文件成功打开并读到结束，就返回 `true`。
- 格式错误、重复键、标量值错误不会让该函数返回 `false`。

## 12. 构造函数（第 106 行）

```cpp
ConfigFile::ConfigFile(const std::string &fName) { this->fName = fName; }
```

单行构造函数：

- 参数名和成员名都叫 `fName`。
- `this->fName` 明确表示成员。
- 右侧 `fName` 表示参数。
- 只复制文件路径，不打开文件、不解析内容。

等价的初始化列表写法通常是：

```cpp
ConfigFile::ConfigFile(const std::string &fName) : fName(fName) {}
```

但本文只解释现状。

## 13. `keyExists()`（第 108～110 行）

```cpp
bool ConfigFile::keyExists(const std::string &key) const {
  return contents.find(key) != contents.end();
}
```

- `contents.find(key)` 返回键对应迭代器。
- 未找到时等于 `contents.end()`。
- 存在返回 `true`。
- 比较区分大小写：`workspace` 和 `Workspace` 是不同键。
- 不自动去除调用参数空格。

`std::map` 查找通常为 `O(log n)`。

## 14. `getValueOfKeyAsString()`（第 112～119 行）

```cpp
std::string ConfigFile::getValueOfKeyAsString(
    const std::string &key, const std::string &defaultValue) {
  if (!keyExists(key)) {
    return defaultValue;
  }

  return contents.find(key)->second;
}
```

### 第 112～113 行：函数签名

返回字符串副本。当前函数没有尾部 `const`，尽管函数体不修改成员。

### 第 114～116 行：缺失键返回默认值

默认值由每个调用点决定。例如：

```cpp
getValueOfKeyAsString("weights_file", "")
```

### 第 118 行：返回保存值

查找键并返回 map 的 `second`，即值字符串。

前面已调用 `keyExists()`，这里再次执行 map 查找。逻辑简单，但进行了两次 `O(log n)` 查询。

## 15. `getValueOfKeyAsStdVectorDouble()`（第 121～128 行）

```cpp
std::vector<double> ConfigFile::getValueOfKeyAsStdVectorDouble(
    const std::string &key, const std::string &defaultValue) {
  std::string s = getValueOfKeyAsString(key, defaultValue);

  std::vector<double> vec = stringToDouble(s);

  return vec;
}
```

逐行行为：

1. 读取键对应字符串；缺失时使用默认字符串。
2. 调用 `stringToDouble()`。
3. 返回转换后的向量。

示例：

```text
"-1 1 -1 1 -1 1" -> {-1.0, 1.0, -1.0, 1.0, -1.0, 1.0}
```

没有检查目标业务要求的长度。若配置写成两个数，函数仍正常返回长度 2 的向量。

## 16. `getValueOfKeyAsStdVectorInt()`（第 130～137 行）

```cpp
std::vector<int> ConfigFile::getValueOfKeyAsStdVectorInt(
    const std::string &key, const std::string &defaultValue) {
  std::string s = getValueOfKeyAsString(key, defaultValue);

  std::vector<int> vec = stringToInt(s);

  return vec;
}
```

流程与 double 向量相同，只是最终调用 `stringToInt()`。

典型用途：

```cfg
hand_axes = 0 2
```

返回：

```cpp
std::vector<int>{0, 2}
```

## 17. `stringToDouble()`（第 139～152 行）

```cpp
std::vector<double> ConfigFile::stringToDouble(const std::string &str) {
  std::vector<double> values;
  std::stringstream ss(str);
  double v;

  while (ss >> v) {
    values.push_back(v);
    if (ss.peek() == ' ') {
      ss.ignore();
    }
  }

  return values;
}
```

### 第 139 行：函数签名

输入完整值字符串，返回 `double` 向量。函数没有尾部 `const`，但不读取或修改成员。

### 第 140 行：创建结果容器

```cpp
std::vector<double> values;
```

初始为空。每成功解析一个数字就追加。

### 第 141 行：创建字符串流

```cpp
std::stringstream ss(str);
```

把字符串包装为流，使用与文件输入类似的 `>>` 转换规则。

### 第 142 行：声明临时值

```cpp
double v;
```

变量在每次成功提取后包含当前数字。

### 第 144 行：循环读取数字

```cpp
while (ss >> v) {
```

流提取会自动跳过前导空白，包括多个空格、制表符和换行类空白。遇到不能转成 `double` 的 token 时循环结束。

示例：

```text
"1 2.5 -3" -> {1.0, 2.5, -3.0}
"1 bad 3"  -> {1.0}
"bad 1"    -> {}
```

函数不会输出转换错误。

### 第 145 行：追加结果

```cpp
values.push_back(v);
```

按输入顺序保存数字。

### 第 146～148 行：忽略一个普通空格

```cpp
if (ss.peek() == ' ') {
  ss.ignore();
}
```

若下一个字符恰好是普通空格，就忽略一个。这个处理不是必需的，因为下一次 `operator>>` 本身会跳过所有标准空白。

它只检查 `' '`，但制表符仍会被下一次提取自动跳过。

### 第 151 行：返回向量

返回已解析前缀。C++ 可通过返回值优化或移动避免昂贵复制。

## 18. `stringToInt()`（第 154～167 行）

```cpp
std::vector<int> ConfigFile::stringToInt(const std::string &str) {
  std::vector<int> values;
  std::stringstream ss(str);
  double v;

  while (ss >> v) {
    values.push_back(v);
    if (ss.peek() == ' ') {
      ss.ignore();
    }
  }

  return values;
}
```

结构与 `stringToDouble()` 相同，但有一个关键差异：

```cpp
std::vector<int> values;
double v;
```

输入先按 `double` 解析，再通过 `values.push_back(v)` 隐式转换为 `int`。

结果示例：

```text
"0 2"    -> {0, 2}
"2.9"    -> {2}
"-2.9"   -> {-2}
"1 bad 2" -> {1}
```

浮点转整数会丢弃小数部分，超出 `int` 可表示范围时行为需要避免。若设计目标是严格整数配置，更合理的是使用 `int v` 并验证整段输入；当前源码没有这样做。

## 19. 正常配置行完整流转

以：

```cfg
voxel_size = 0.003 # meters
```

为例：

1. `getline()` 得到整行。
2. `temp.empty()` 为假。
3. `removeComment()` 删除 `# meters`。
4. `onlyWhitespace()` 为假。
5. `parseLine()` 找到 `=`。
6. `validLine()` 确认等号后存在非空格字符。
7. `extractContents()` 删除前导空白。
8. `extractKey()` 得到 `voxel_size`。
9. `extractValue()` 得到 `0.003`。
10. `keyExists()` 为假。
11. 插入 `contents["voxel_size"] = "0.003"`。
12. 调用 `getValueOfKey<double>("voxel_size", 0.003)` 时，头文件模板把字符串转为 `double`。

## 20. 各类输入的实际结果

| 输入行 | 当前结果 |
|---|---|
| 空行 | 跳过 |
| `# comment` | 删除后跳过 |
| `key = value` | 保存键和值 |
| `key=value # note` | 保存 `key -> value` |
| `key = a b c` | 保存完整字符串 `a b c` |
| 重复 `key` | 打印错误，保留首值 |
| `= value` | 打印格式错误，仍继续抽取 |
| `key =` | 打印格式错误，仍继续抽取空值 |
| `text without equals` | 打印缺分隔符，仍继续抽取 |
| 只有普通空格 | 跳过 |
| 只有制表符 | 可能进入空字符串越界路径 |
| `key = 1 bad 2` 读 double 向量 | 返回 `{1}` |
| `key = true` 读 bool | 当前流配置下转换可能失败 |

## 21. 当前实现风险清单

### 高风险

- `string_to_T<T>()` 转换失败时可能返回未初始化基础类型。
- `validLine()` 可能对空 `temp` 访问 `temp[0]`。
- `parseLine()` 检测错误后仍调用 `extractContents()`。
- 向量长度完全不校验，调用方可能越界访问。

### 中风险

- `stringToInt()` 用 `double` 临时变量，接受并截断小数。
- `ExtractKeys()` 返回 `true` 不代表内容合法。
- 只含制表符的行不被 `onlyWhitespace()` 识别。
- 值中 `#` 无法转义。
- 重复调用 `ExtractKeys()` 不清空旧 `contents`。

### 低风险或接口质量问题

- 多个只读 getter 和转换函数缺少尾部 `const`。
- 重复键错误不含键名和行号。
- `getValueOfKeyAsString()` 先查存在性，再查值，执行两次 map 查询。
- `stringToDouble()` 和 `stringToInt()` 中手动忽略一个空格没有必要。
- 命名风格 `ExtractKeys` 与其他方法不一致。

本文记录当前代码事实，不修改解析器行为。
