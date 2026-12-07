#ifndef CS418_RAYTRACER_HPP
#define CS418_RAYTRACER_HPP

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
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

struct Material
{
  Color color{1.0, 1.0, 1.0};
  Color shininess{0.0, 0.0, 0.0};
  double roughness = 0.0;
};

struct Sphere
{
  Vec3 center;
  double radius = 0.0;
  Material material;
};

struct Plane
{
  Vec3 normal;
  double d = 0.0;
  Material material;
};

struct Triangle
{
  Vec3 v0;
  Vec3 v1;
  Vec3 v2;
  Material material;
};

struct Sun
{
  Vec3 direction;
  Color color{1.0, 1.0, 1.0};
};

struct Bulb
{
  Vec3 position;
  Color color{1.0, 1.0, 1.0};
};

enum class ObjectKind
{
  Sphere,
  Plane,
  Triangle,
};

struct Hit
{
  double t = 0.0;
  ObjectKind kind = ObjectKind::Sphere;
  std::size_t index = 0;
};

class Raytracer
{
 public:
  void ConfigureOutput(unsigned width, unsigned height, std::string filename);
  void SetColor(double r, double g, double b);
  void SetShininess(double r, double g, double b);
  void SetRoughness(double sigma);
  void SetEye(double x, double y, double z);
  void SetForward(double x, double y, double z);
  void SetUp(double x, double y, double z);
  void SetExpose(double value);
  void SetBounces(int depth);
  void SetAa(unsigned samples);
  void SetDof(double focus, double lens);
  void SetFisheye();
  void SetPanorama();
  void AddSphere(double x, double y, double z, double radius);
  void AddSun(double x, double y, double z);
  void AddBulb(double x, double y, double z);
  void AddPlane(double a, double b, double c, double d);
  void AddVertex(double x, double y, double z);
  void AddTriangle(int i1, int i2, int i3);
  void Render();
  void Save() const;

  unsigned Width() const { return width_; }
  unsigned Height() const { return height_; }
  const std::string& OutputFilename() const { return outputFilename_; }
  const std::vector<std::uint8_t>& Pixels() const { return pixels_; }

 private:
  void RequireConfigured() const;
  void RecomputeCameraBasis();
  Material CurrentMaterial() const;
  std::optional<Ray> PrimaryRay(double x, double y) const;
  Ray ApplyDof(const Ray& ray) const;
  std::optional<Hit> IntersectScene(const Ray& ray, double tMin,
                                    double tMax) const;
  Vec3 NormalAt(const Hit& hit, const Vec3& point) const;
  const Material& MaterialAt(const Hit& hit) const;
  Color ShadeLights(const Vec3& point, const Vec3& normal,
                    const Material& material) const;
  Color Trace(const Ray& ray, int depth) const;
  void WritePixel(unsigned x, unsigned y, const Color& linear, double alpha);

  unsigned width_ = 0;
  unsigned height_ = 0;
  std::string outputFilename_;
  std::vector<std::uint8_t> pixels_;

  Vec3 eye_{0.0, 0.0, 0.0};
  Vec3 forward_{0.0, 0.0, -1.0};
  Vec3 upTarget_{0.0, 1.0, 0.0};
  Vec3 right_{1.0, 0.0, 0.0};
  Vec3 up_{0.0, 1.0, 0.0};

  Color currentColor_{1.0, 1.0, 1.0};
  Color currentShininess_{0.0, 0.0, 0.0};
  double currentRoughness_ = 0.0;

  bool exposeEnabled_ = false;
  double exposeValue_ = 1.0;
  int bounces_ = 4;
  unsigned aaSamples_ = 1;
  bool dofEnabled_ = false;
  double dofFocus_ = 1.0;
  double dofLens_ = 0.0;
  bool fisheye_ = false;
  bool panorama_ = false;

  std::vector<Sphere> spheres_;
  std::vector<Plane> planes_;
  std::vector<Triangle> triangles_;
  std::vector<Vec3> vertices_;
  std::vector<Sun> suns_;
  std::vector<Bulb> bulbs_;
};

Raytracer RenderFile(const std::string& inputFilename);

}  // namespace ray

#endif
