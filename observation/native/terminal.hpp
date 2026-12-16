#pragma once
#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <iostream>
#include <string>
#include <string_view>
#include <sys/ioctl.h>
#include <unistd.h>

namespace harness::terminal {
inline constexpr const char *bronze = "\033[38;2;185;130;77m";
inline constexpr const char *bold = "\033[1m";
inline constexpr const char *reset = "\033[0m";
inline bool interactive(FILE *stream = stdout) {
  const auto *term = std::getenv("TERM");
  return ::isatty(::fileno(stream)) && (!term || std::string_view(term) != "dumb");
}
inline bool color(FILE *stream = stdout) {
  return interactive(stream) && !std::getenv("NO_COLOR");
}
inline std::string safe(std::string_view value) {
  std::string result;
  for (const char character : value) {
    const auto c = static_cast<unsigned char>(character);
    if (c < 32 || c == 127) {
      constexpr char hex[] = "0123456789abcdef";
      result += "\\x"; result += hex[c >> 4]; result += hex[c & 15];
    } else result += static_cast<char>(c);
  }
  return result;
}
inline std::string styled(std::string_view value, const char *style) {
  return color() ? std::string(style) + safe(value) + reset : safe(value);
}
inline std::size_t width() {
  winsize size{};
  return ::ioctl(STDOUT_FILENO, TIOCGWINSZ, &size) == 0 && size.ws_col > 0
    ? size.ws_col : 88;
}
inline void heading(std::string_view title) {
  std::cout << styled("rearguard", bronze) << "  " << styled(title, bold) << '\n';
}
inline void section(std::string_view title) {
  std::cout << '\n' << "  " << styled(title, bronze) << '\n';
}
inline void line(std::string_view value, std::size_t indent = 2) {
  const auto clean = safe(value);
  const auto available = std::max<std::size_t>(width(), indent + 12) - indent;
  std::size_t start = 0;
  do {
    std::size_t end = std::min(start + available, clean.size());
    if (end < clean.size()) {
      const auto space = clean.rfind(' ', end);
      if (space != std::string::npos && space > start) end = space;
      // Never split a UTF-8 code point.
      while (end > start && (static_cast<unsigned char>(clean[end]) & 0xc0) == 0x80) --end;
    }
    auto segment = clean.substr(start, end - start);
    while (!segment.empty() && segment.back() == ' ') segment.pop_back();
    std::cout << std::string(indent, ' ') << segment << '\n';
    start = end;
    while (start < clean.size() && clean[start] == ' ') ++start;
  } while (start < clean.size());
}
inline void field(std::string_view key, std::string_view value) {
  line(std::string(key) + "  " + std::string(value));
}
inline void success(std::string_view message) {
  std::cout << "  " << styled("✓", bronze) << ' ' << safe(message) << '\n';
}
inline void error(std::string_view command, std::string_view message) {
  const bool enabled = color(stderr);
  std::cerr << (enabled ? bronze : "") << "✗ ERROR  rearguard " << safe(command)
            << ": " << safe(message) << (enabled ? reset : "") << '\n';
}
} // namespace harness::terminal
