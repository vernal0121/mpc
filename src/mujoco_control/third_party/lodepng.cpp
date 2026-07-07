#include "lodepng.h"

#include <png.h>

namespace lodepng {

unsigned encode(const std::string& filename, const unsigned char* image,
                unsigned width, unsigned height, LodePNGColorType color_type) {
  if (!image || !width || !height || color_type != LCT_RGB) return 1;
  png_image png{};
  png.version = PNG_IMAGE_VERSION;
  png.width = width;
  png.height = height;
  png.format = PNG_FORMAT_RGB;
  return png_image_write_to_file(&png, filename.c_str(), 0, image, 0, nullptr) ? 0 : 1;
}

}  // namespace lodepng
