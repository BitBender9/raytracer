#ifndef CS418_RAYTRACER_HPP
#define CS418_RAYTRACER_HPP

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace ray
{

using Vec3 = std::array<double, 3>;
using Color = std::array<double, 3>;

struct Ray
{
  Vec3 origin;
  Vec3 direction;
};

struct Sphere
{
  Vec3 center;
  double radius = 0.0;
  Color color{1.0, 1.0, 1.0};
};

struct Sun
{
  Vec3 direction;
  Color color{1.0, 1.0, 1.0};
};

struct Hit
{
  double t = 0.0;
  std::size_t sphereIndex = 0;
};

class Raytracer
{
 public:
  void ConfigureOutput(unsigned width, unsigned height, std::string filename);
  void SetColor(double r, double g, double b);
  void AddSphere(double x, double y, double z, double radius);
  void AddSun(double x, double y, double z);
  void Render();
  void Save() const;

  unsigned Width() const { return width_; }
  unsigned Height() const { return height_; }
  const std::string& OutputFilename() const { return outputFilename_; }
  const std::vector<std::uint8_t>& Pixels() const { return pixels_; }

 private:
  void RequireConfigured() const;
  Ray PrimaryRay(unsigned x, unsigned y) const;
  Color Shade(const Ray& ray) const;
  void WritePixel(unsigned x, unsigned y, const Color& linear, bool hit);

  unsigned width_ = 0;
  unsigned height_ = 0;
  std::string outputFilename_;
  std::vector<std::uint8_t> pixels_;

  Vec3 eye_{0.0, 0.0, 0.0};
  Vec3 forward_{0.0, 0.0, -1.0};
  Vec3 right_{1.0, 0.0, 0.0};
  Vec3 up_{0.0, 1.0, 0.0};

  Color currentColor_{1.0, 1.0, 1.0};
  std::vector<Sphere> spheres_;
  std::vector<Sun> suns_;
};

Raytracer RenderFile(const std::string& inputFilename);

}  // namespace ray

#endif
