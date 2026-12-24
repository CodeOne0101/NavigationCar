#include "matcher.hpp"

#include <array>
#include <charconv>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <unordered_map>

namespace localization {
namespace {
using Tokens = std::vector<std::string>;

[[noreturn]] void invalid(const std::string& reason) {
  throw std::runtime_error("MAP-002 先验 PCD " + reason);
}

uint32_t positive(const std::string& text) {
  uint32_t value = 0;
  const auto end = text.data() + text.size();
  const auto result = std::from_chars(text.data(), end, value);
  if (result.ec != std::errc{} || result.ptr != end || !value) invalid("维度或字段长度无效");
  return value;
}

struct Field {
  char type;
  uint32_t size, count;
  int axis;
};

double ascii_value(const std::string& text, const Field& field) {
  const auto begin = text.data(), end = begin + text.size();
  if (field.type == 'F') {
    char* tail = nullptr;
    const double value = std::strtod(begin, &tail);
    if (text.find_first_not_of("0123456789.eE+-") != std::string::npos ||
        tail != end || !std::isfinite(value) ||
        (field.size == 4 && std::abs(value) > std::numeric_limits<float>::max()))
      invalid("文本浮点值无效或越界");
    return value;
  }
  const bool signed_type = field.type == 'I';
  const int64_t bound = int64_t{1} << (field.size * 8 - signed_type);
  const bool plus = text.front() == '+';
  int64_t value = 0;
  const auto result = std::from_chars(begin + plus, end, value);
  if (result.ec != std::errc{} || result.ptr != end || (plus && text[1] == '-') ||
      value < (signed_type ? -bound : 0) || value >= bound)
    invalid("文本整数无效或越界");
  return static_cast<double>(value);
}
}  // namespace

Points load_map(const std::string& path) {
  // 显式校验 XYZ，防止类型不匹配时被通用格式转换器静默置零。
  std::ifstream stream(path, std::ios::binary);
  if (!stream) invalid("不可读 " + path);
  std::unordered_map<std::string, Tokens> header;
  std::array<char, 8193> line{};
  for (int i = 0; i < 128 && stream.getline(line.data(), line.size()); ++i) {
    if (stream.eof() || stream.gcount() > 8192 ||
        std::any_of(line.begin(), line.begin() + stream.gcount() - 1,
                    [](unsigned char c) { return !c || c > 127; }))
      invalid("头部不是完整的 ASCII 行");
    std::istringstream row(line.data());
    std::string key, value;
    if (!(row >> key) || key.front() == '#') continue;
    if (key.find_first_of("abcdefghijklmnopqrstuvwxyz") != std::string::npos)
      invalid("头字段必须为大写");
    auto [field, inserted] = header.try_emplace(key);
    if (!inserted) invalid("头字段重复 " + key);
    while (row >> value) field->second.push_back(value);
    if (key == "DATA") break;
  }
  auto scalar = [&](const std::string& key) {
    if (header[key].size() != 1) invalid("头字段缺失或无效 " + key);
    return header[key].front();
  };
  const auto format = scalar("DATA");
  const auto count = positive(scalar("POINTS"));
  const auto width = positive(scalar("WIDTH"));
  if (uint64_t(width) * positive(scalar("HEIGHT")) != count)
    invalid("点数与宽高不一致");
  const auto& fields = header["FIELDS"];
  const auto& sizes = header["SIZE"];
  const auto& types = header["TYPE"];
  if (!header.count("COUNT")) header["COUNT"].assign(fields.size(), "1");
  const auto& counts = header["COUNT"];
  if (fields.size() != sizes.size() || fields.size() != types.size() || fields.size() != counts.size())
    invalid("字段声明不完整");
  std::array<std::size_t, 3> offsets{};
  std::array<bool, 3> found{};
  std::vector<Field> layout;
  std::size_t stride = 0;
  for (std::size_t i = 0; i < fields.size(); ++i) {
    const auto size = positive(sizes[i]), n = positive(counts[i]);
    const bool valid_type = types[i] == "F" ? size == 4 || size == 8 :
      (types[i] == "I" || types[i] == "U") && (size == 1 || size == 2 || size == 4);
    if (!valid_type || uint64_t(n) * size > UINT32_MAX - stride) invalid("字段类型或长度无效");
    if (fields[i] != "_" && std::find(fields.begin(), fields.begin() + i, fields[i]) != fields.begin() + i)
      invalid("点字段重复 " + fields[i]);
    int axis = -1;
    if (fields[i].size() == 1 && fields[i][0] >= 'x' && fields[i][0] <= 'z') {
      axis = fields[i][0] - 'x';
      if (found[axis] || types[i] != "F" || size != 4 || n != 1) invalid("XYZ 必须是唯一的单个 FLOAT32");
      found[axis] = true;
      offsets[axis] = stride;
    }
    layout.push_back({types[i][0], size, n, axis});
    stride += uint64_t(n) * size;
  }
  if (!found[0] || !found[1] || !found[2]) invalid("缺少 XYZ");
  if (uint64_t(width) * stride > UINT32_MAX) invalid("每行字节数超出 uint32 上限");
  const auto start = stream.tellg();
  if (start < 0) invalid("缺少数据");
  const auto remaining = std::filesystem::file_size(path) - static_cast<std::size_t>(start);
  Points points;
  if (format == "binary") {
    if (remaining != uint64_t(count) * stride) invalid("二进制数据长度错误");
    points.resize(count);
    // 常规点顺序读取。超宽字段只定位三个标量，避免为单点分配与填充长度相等的缓冲区。
    std::vector<char> data(stride <= 65536 ? stride : 0);
    for (std::size_t i = 0; i < count; ++i) {
      auto& p = points[i];
      if (data.empty()) {
        for (int j = 0; j < 3; ++j) {
          stream.seekg(start + static_cast<std::streamoff>(i * stride + offsets[j]));
          if (!stream.read(reinterpret_cast<char*>(&p[j]), sizeof(float))) invalid("二进制数据截断");
        }
      } else {
        if (!stream.read(data.data(), stride)) invalid("二进制数据截断");
        for (int j = 0; j < 3; ++j) std::memcpy(&p[j], data.data() + offsets[j], sizeof(float));
      }
      if (!p.allFinite()) invalid("含非有限坐标");
    }
  } else if (format == "ascii") {
    // 逐行读取，不能以未校验的 POINTS 值分配整张地图。
    std::string text, value;
    while (std::getline(stream, text)) {
      std::istringstream row(text);
      if (!(row >> std::ws) || row.eof()) continue;
      if (points.size() >= count) invalid("文本点数超出声明");
      auto& p = points.emplace_back();
      for (const auto& field : layout) {
        for (uint32_t j = 0; j < field.count; ++j) {
          if (!(row >> value)) invalid("文本行缺少字段");
          const auto number = ascii_value(value, field);
          if (field.axis >= 0) p[field.axis] = static_cast<float>(number);
        }
      }
      if (row >> value) invalid("文本行字段多于声明");
    }
    if (!stream.eof() || points.size() != count) invalid("文本点数与声明不符");
  } else {
    invalid("仅支持 binary 或 ascii");
  }
  return points;
}
}  // namespace localization
