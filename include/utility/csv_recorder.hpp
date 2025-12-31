#pragma once
// csv_recorder.hpp — single-header CSV writer (C++17, no deps)
// 
// Goals
// - Write **plain CSV** readable by Excel/Numbers/LibreOffice.
// - One file, no third-party libs.
// - Safe quoting/escaping (RFC4180-ish): fields containing comma, quote, or newline
//   are wrapped in double-quotes; internal quotes doubled.
// - Thread-safe writes (mutex). Optional row buffering.
// - Writes header row once (unless appending to existing file that already has one).
//
// Usage
//   #include "csv_recorder.hpp"
//   csv::Writer w;
//   w.open("/data/imu.csv", {"time_ns","ax","ay","az","gx","gy","gz"});
//   w.writeRow({to_string(t), to_string(ax), to_string(ay), ...});
//   // or numeric overloads
//   w.writeRow(t, ax, ay, az, gx, gy, gz);
//   w.close();
//
// Notes
// - Default delimiter is ','. You can set to ';' for locales using comma decimal.
// - On Windows, Excel accepts '\n'. If you prefer CRLF, set windows_newlines=true.
// - Appending: open(path, headers, /*append=*/true) — detects header and avoids
//   writing it twice if the file is non-empty.
//
// MIT License
// (c) 2025

#include <fstream>
#include <string>
#include <vector>
#include <mutex>
#include <sstream>
#include <iomanip>
#include <limits>
#include <type_traits>
#include <cstdio>
#include <filesystem>
#include <ctime>
#include <mutex>
#include <atomic>
#include "utility/project_path_resolver.h"

namespace csv {

// --- Global logging session: centralize directory creation per run ---
struct Session {
  // Initialize once per process. log_name is optional tag you provide (e.g., robot id or run tag).
  static void init(const std::string& log_name = std::string()) {
    std::call_once(once_, [&]{
      base_ = getPath("log");

      // timestamp folder: YYYYMM_HHMM
      auto now = std::chrono::system_clock::now();
      std::time_t tt = std::chrono::system_clock::to_time_t(now);
      std::tm tm{};
#if defined(_WIN32)
      localtime_s(&tm, &tt);
#else
      localtime_r(&tt, &tm);
#endif
      char buf[32];
      std::snprintf(buf, sizeof(buf), "%04d%02d%02d_%02d%02d",
                    tm.tm_year+1900, tm.tm_mon+1, tm.tm_mday, tm.tm_hour, tm.tm_min);
      session_dir_ = base_ + "/" + buf;
      if (!log_name.empty()) session_dir_ += std::string("_") + log_name;
      std::filesystem::create_directories(session_dir_);
    });
  }
  static const std::string& dir() {
    if (session_dir_.empty()) init("");
    return session_dir_;
  }
  static void set_base_dir(const std::string& base) {
    // Only effective if called before first init().
    base_ = base;
  }
private:
  static inline std::once_flag once_{};
  static inline std::string base_{};
  static inline std::string session_dir_{};
};

class Writer {
public:
  // Helper: open inside the global Session directory using a stem (e.g., "imu" -> .../imu.csv)
  bool openInSession(const std::string& stem,
                     const std::vector<std::string>& header) {
    return open(makePathInSession_(stem), header);
  }
  private:
  static std::string makePathInSession_(const std::string& stem) {
    Session::init();
    std::string filename = stem;
    // ensure .csv suffix
    if (filename.size() < 4 || filename.substr(filename.size()-4) != ".csv") {
      filename += ".csv";
    }
    return Session::dir() + "/" + filename;
  }
public:
public:
  struct Options {
    char delimiter = ',';          // CSV separator
    bool windows_newlines = false; // if true: "\r\n" else "\n"
    size_t flush_every_n = 0;      // 0 = never auto-flush; else flush every N rows
    bool append = false;           // open in append mode, auto-skip header if file non-empty
  };

  Writer() = default;
  ~Writer() { close(); }

  // Open file and (optionally) write header. If append=true and file already has content,
  // header is not written again.
  bool open(const std::string& path,
            const std::vector<std::string>& header) {
    Options def{};
    return open(path, header, def);
  }

  bool open(const std::string& path,
            const std::vector<std::string>& header,
            const Options& opt) {
    std::lock_guard<std::mutex> lk(mu_);
    if (ofs_.is_open()) return true;
    path_ = path; header_ = header; opt_ = opt;

    std::ios_base::openmode mode = std::ios::out;
    mode |= std::ios::binary; // be explicit; we'll handle newlines
    if (opt_.append) mode |= std::ios::app;

    // If appending, we need to know whether file has content.
    bool has_content = false;
    if (opt_.append) {
      std::FILE* f = std::fopen(path.c_str(), "rb");
      if (f) { has_content = (std::fseek(f, 0, SEEK_END)==0 && std::ftell(f) > 0); std::fclose(f); }
    }

    ofs_.open(path, mode);
    if (!ofs_.good()) return false;

    row_count_ = 0; buffered_rows_ = 0; wrote_header_ = false;

    if (!(opt_.append && has_content)) {
      if (!header_.empty()) {
        writeLineUnlocked_(header_);
        wrote_header_ = true;
      }
    } else {
      wrote_header_ = true; // assume header already exists
    }
    return true;
  }

  void close() {
    std::lock_guard<std::mutex> lk(mu_);
    if (ofs_.is_open()) {
      ofs_.flush();
      ofs_.close();
    }
    row_count_ = 0; buffered_rows_ = 0; wrote_header_ = false;
    path_.clear(); header_.clear();
  }

  void flush() {
    std::lock_guard<std::mutex> lk(mu_);
    if (ofs_.is_open()) ofs_.flush();
  }

  // Generic string-vector API
  bool writeRow(const std::vector<std::string>& cells) {
    std::lock_guard<std::mutex> lk(mu_);
    if (!ofs_.is_open()) return false;
    writeLineUnlocked_(cells);
    postWriteUnlocked_();
    return true;
  }

  // Convenience: variadic numeric/text API — converts to string with reasonable formatting
  template <typename... Ts>
  bool writeRow(const Ts&... fields) {
    std::vector<std::string> v; v.reserve(sizeof...(Ts));
    pushAll_(v, fields...);
    return writeRow(v);
  }

  // Change delimiter at runtime (must be called before writes for consistency)
  void setDelimiter(char d) { std::lock_guard<std::mutex> lk(mu_); opt_.delimiter = d; }

private:
  // Convert any basic type to string; floats use max precision without trailing zeros
  template <typename T>
  static std::string toString_(const T& x) {
    if constexpr (std::is_same<T, std::string>::value) {
      return x;
    } else if constexpr (std::is_arithmetic<T>::value) {
      if constexpr (std::is_floating_point<T>::value) {
        std::ostringstream oss; oss.setf(std::ios::fmtflags(0), std::ios::floatfield);
        // Use max_digits10 to preserve round-trip safety
        oss << std::setprecision(std::numeric_limits<T>::max_digits10) << x;
        return oss.str();
      } else {
        return std::to_string(x);
      }
    } else {
      std::ostringstream oss; oss << x; return oss.str();
    }
  }

  template <typename T, typename... Ts>
  static void pushAll_(std::vector<std::string>& v, const T& head, const Ts&... tail) {
    v.emplace_back(toString_(head));
    if constexpr (sizeof...(Ts) > 0) pushAll_(v, tail...);
  }

  static bool needsQuote_(const std::string& s, char delim) {
    for (unsigned char c : s) {
      if (c == '"' || c == '\n' || c == '\r' || c == (unsigned char)delim) return true;
    }
    return false;
  }

  static void writeEscaped_(std::ostream& os, const std::string& s, char delim) {
    if (!needsQuote_(s, delim)) {
      os << s; return;
    }
    os << '"';
    for (unsigned char c : s) {
      if (c == '"') os << '"'; // double it
      os << c;
    }
    os << '"';
  }

  void writeLineUnlocked_(const std::vector<std::string>& cells) {
    const char nl1 = opt_.windows_newlines ? '\r' : '\n';
    const bool crlf = opt_.windows_newlines;
    for (size_t i=0;i<cells.size();++i) {
      if (i) ofs_ << opt_.delimiter;
      writeEscaped_(ofs_, cells[i], opt_.delimiter);
    }
    if (crlf) ofs_ << nl1 << '\n'; else ofs_ << nl1;
  }

  void postWriteUnlocked_() {
    ++row_count_; ++buffered_rows_;
    if (opt_.flush_every_n && buffered_rows_ >= opt_.flush_every_n) {
      ofs_.flush(); buffered_rows_ = 0;
    }
  }

private:
  std::mutex mu_;
  std::ofstream ofs_;
  std::string path_;
  std::vector<std::string> header_;
  Options opt_;
  size_t row_count_ = 0;
  size_t buffered_rows_ = 0;
  bool wrote_header_ = false;
};

} // namespace csv

