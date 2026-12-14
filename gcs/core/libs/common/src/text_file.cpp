#include "rs/common/text_file.hpp"

#include <fstream>
#include <iterator>

namespace rs {

namespace {
std::unexpected<Error> io_error(const std::filesystem::path& path, std::string what) {
  return fail(make_error(ErrorCode::kConfig, std::move(what)).with("path", path.string()));
}
}  // namespace

Result<std::string> read_text_file(const std::filesystem::path& path) {
  std::ifstream in(path, std::ios::binary);
  if (!in) return io_error(path, "cannot open " + path.filename().string());
  std::string text{std::istreambuf_iterator<char>(in), {}};
  if (in.bad()) return io_error(path, "cannot read " + path.filename().string());
  return text;
}

Status write_text_file(const std::filesystem::path& path, std::string_view text) {
  auto tmp = path;
  tmp += ".tmp";
  std::error_code ec;
  {
    std::ofstream out(tmp, std::ios::binary | std::ios::trunc);
    out << text;
    out.flush();
    if (!out) {
      std::filesystem::remove(tmp, ec);
      return io_error(path, "cannot write " + path.filename().string());
    }
  }
  std::filesystem::rename(tmp, path, ec);
  if (ec) {
    const std::string why = ec.message();
    std::filesystem::remove(tmp, ec);
    return io_error(path, "cannot replace " + path.filename().string() + ": " + why);
  }
  return ok();
}

}  // namespace rs
