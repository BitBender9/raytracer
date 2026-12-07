#include "raytracer.hpp"

#include "uselibpng.h"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <limits>
#include <random>
#include <sstream>
#include <stdexcept>
#include <utility>

namespace ray
{
namespace
{

constexpr double kEpsilon = 1e-5;
constexpr double kPi = 3.14159265358979323846;

// Random numbers only used by the anti-aliasing, depth of field, and
// roughness electives. Core renderer is fully deterministic.
thread_local std::mt19937 gRng{std::random_device{}()};

double RandomDouble()
{
  std::uniform_real_distribution<double> dist(0.0, 1.0);
  return dist(gRng);
}

double RandomGaussian(double sigma)
{
  std::normal_distribution<double> dist(0.0, sigma);
  return dist(gRng);
}

Vec3 Subtract(const Vec3& left, const Vec3& right)
{
  Vec3 result{};
  for (std::size_t i = 0; i < result.size(); ++i)
  {
    result[i] = left[i] - right[i];
  }
  return result;
}

Vec3 Add(const Vec3& left, const Vec3& right)
{
  Vec3 result{};
  for (std::size_t i = 0; i < result.size(); ++i)
  {
    result[i] = left[i] + right[i];
  }
  return result;
}

Vec3 Multiply(const Vec3& value, double scalar)
{
  Vec3 result{};
  for (std::size_t i = 0; i < result.size(); ++i)
  {
    result[i] = value[i] * scalar;
  }
  return result;
}

Vec3 Multiply(const Vec3& left, const Vec3& right)
{
  Vec3 result{};
  for (std::size_t i = 0; i < result.size(); ++i)
  {
    result[i] = left[i] * right[i];
  }
  return result;
}

Vec3 Cross(const Vec3& left, const Vec3& right)
{
  return {left[1] * right[2] - left[2] * right[1],
          left[2] * right[0] - left[0] * right[2],
          left[0] * right[1] - left[1] * right[0]};
}

double Dot(const Vec3& left, const Vec3& right)
{
  double sum = 0.0;
  for (std::size_t i = 0; i < left.size(); ++i)
  {
    sum += left[i] * right[i];
  }
  return sum;
}

double Length(const Vec3& value)
{
  return std::sqrt(Dot(value, value));
}

Vec3 Normalize(const Vec3& value)
{
  const double length = Length(value);
  if (length == 0.0)
  {
    throw std::runtime_error("cannot normalize a zero-length vector");
  }
  return Multiply(value, 1.0 / length);
}

Vec3 At(const Ray& ray, double t)
{
  return Add(ray.origin, Multiply(ray.direction, t));
}

// Mirror direction from the GLSL spec: I - 2(N.I)N
Vec3 Reflect(const Vec3& incident, const Vec3& normal)
{
  return Subtract(incident, Multiply(normal, 2.0 * Dot(normal, incident)));
}

double LinearToSrgb(double linear)
{
  const double clamped = std::clamp(linear, 0.0, 1.0);
  if (clamped <= 0.0031308)
  {
    return 12.92 * clamped;
  }
  return 1.055 * std::pow(clamped, 1.0 / 2.4) - 0.055;
}

std::uint8_t ToByte(double channel)
{
  const double clamped = std::clamp(channel, 0.0, 1.0);
  // Truncate rather than round to match the reference outputs
  // (e.g. ray-sun pixel (55, 45): sRGB 194.62 -> 194).
  return static_cast<std::uint8_t>(clamped * 255.0);
}

std::runtime_error LineError(std::size_t lineNumber,
                             const std::string& message)
{
  return std::runtime_error("line " + std::to_string(lineNumber) + ": " +
                            message);
}

void EnsureNoExtra(std::istringstream& input, std::size_t lineNumber)
{
  std::string extra;
  if (input >> extra)
  {
    throw LineError(lineNumber, "unexpected value '" + extra + "'");
  }
}

std::optional<double> IntersectSphere(const Ray& ray, const Sphere& sphere,
                                      double tMin, double tMax)
{
  const Vec3 oc = Subtract(ray.origin, sphere.center);
  const double b = Dot(oc, ray.direction);
  const double c = Dot(oc, oc) - sphere.radius * sphere.radius;
  const double discriminant = b * b - c;
  if (discriminant < 0.0)
  {
    return std::nullopt;
  }

  const double sqrtDisc = std::sqrt(discriminant);
  const double t0 = -b - sqrtDisc;
  if (t0 > tMin && t0 < tMax)
  {
    return t0;
  }
  const double t1 = -b + sqrtDisc;
  if (t1 > tMin && t1 < tMax)
  {
    return t1;
  }
  return std::nullopt;
}

// Solves Ax + By + Cz + D = 0 for the point o + t*d.
// Rays parallel to plane never hit it.
std::optional<double> IntersectPlane(const Ray& ray, const Plane& plane,
                                     double tMin, double tMax)
{
  const double denom = Dot(plane.normal, ray.direction);
  if (std::abs(denom) < 1e-12)
  {
    return std::nullopt;
  }
  const double t = -(Dot(plane.normal, ray.origin) + plane.d) / denom;
  if (t > tMin && t < tMax)
  {
    return t;
  }
  return std::nullopt;
}

// Moller-Trumbore method for triangle intersections: u and v are the
// barycentric coordinates, and the ray hits only if both are inside the
// triangle (u >= 0, v >= 0, u + v <= 1).
std::optional<double> IntersectTriangle(const Ray& ray, const Triangle& tri,
                                        double tMin, double tMax)
{
  const Vec3 edge1 = Subtract(tri.v1, tri.v0);
  const Vec3 edge2 = Subtract(tri.v2, tri.v0);
  const Vec3 pvec = Cross(ray.direction, edge2);
  const double det = Dot(edge1, pvec);
  if (std::abs(det) < 1e-12)
  {
    return std::nullopt;
  }
  const double invDet = 1.0 / det;
  const Vec3 tvec = Subtract(ray.origin, tri.v0);
  const double u = Dot(tvec, pvec) * invDet;
  if (u < 0.0 || u > 1.0)
  {
    return std::nullopt;
  }
  const Vec3 qvec = Cross(tvec, edge1);
  const double v = Dot(ray.direction, qvec) * invDet;
  if (v < 0.0 || u + v > 1.0)
  {
    return std::nullopt;
  }
  const double t = Dot(edge2, qvec) * invDet;
  if (t > tMin && t < tMax)
  {
    return t;
  }
  return std::nullopt;
}

// Turns tri index into a position in the vertex list
// Positive indices start at 1, and negative ones count back from the end,
// -1 is the most recent xyz.
std::size_t ResolveVertexIndex(int index, std::size_t count)
{
  if (index > 0)
  {
    const std::size_t resolved = static_cast<std::size_t>(index) - 1;
    if (resolved >= count)
    {
      throw std::out_of_range("triangle vertex index out of range");
    }
    return resolved;
  }
  if (index < 0)
  {
    const std::size_t resolved =
        count - static_cast<std::size_t>(-index);
    if (static_cast<std::size_t>(-index) > count)
    {
      throw std::out_of_range("triangle vertex index out of range");
    }
    return resolved;
  }
  throw std::invalid_argument("triangle vertex index cannot be zero");
}

}  // namespace

void Raytracer::ConfigureOutput(unsigned width, unsigned height,
                                std::string filename)
{
  if (width == 0 || height == 0)
  {
    throw std::invalid_argument("PNG dimensions must be positive");
  }
  if (filename.empty())
  {
    throw std::invalid_argument("PNG filename must not be empty");
  }
  if (static_cast<std::size_t>(width) >
      std::numeric_limits<std::size_t>::max() /
          static_cast<std::size_t>(height))
  {
    throw std::overflow_error("PNG dimensions are too large");
  }
  const std::size_t pixelCount =
      static_cast<std::size_t>(width) * static_cast<std::size_t>(height);
  if (pixelCount > std::numeric_limits<std::size_t>::max() / 4)
  {
    throw std::overflow_error("PNG dimensions are too large");
  }

  width_ = width;
  height_ = height;
  outputFilename_ = std::move(filename);
  pixels_.assign(pixelCount * 4, 0);
}

void Raytracer::SetColor(double r, double g, double b)
{
  currentColor_ = {r, g, b};
}

void Raytracer::SetShininess(double r, double g, double b)
{
  currentShininess_ = {r, g, b};
}

void Raytracer::SetRoughness(double sigma)
{
  currentRoughness_ = sigma;
}

// Whenever forward or up changes, redo right and up so they
// stay perpendicular to forward and to each other:
// right = normalize(forward x up)
// up = normalize(right x forward)
// the order of forward and up in the file matters
void Raytracer::RecomputeCameraBasis()
{
  right_ = Normalize(Cross(forward_, upTarget_));
  up_ = Normalize(Cross(right_, forward_));
}

// where primary rays start
void Raytracer::SetEye(double x, double y, double z)
{
  eye_ = {x, y, z};
}

// forward is not normalized, so a longer vector zooms in
void Raytracer::SetForward(double x, double y, double z)
{
  forward_ = {x, y, z};
  RecomputeCameraBasis();
}

void Raytracer::SetUp(double x, double y, double z)
{
  upTarget_ = {x, y, z};
  RecomputeCameraBasis();
}

// switches on the 1 - e^(-v * light) tone mapping
void Raytracer::SetExpose(double value)
{
  exposeEnabled_ = true;
  exposeValue_ = value;
}

// how many times a reflected ray bounces (default is 4)
void Raytracer::SetBounces(int depth)
{
  bounces_ = depth;
}

// rays per pixel... never go below 1 so the average below
// can't divide by zero.
void Raytracer::SetAa(unsigned samples)
{
  aaSamples_ = std::max(1u, samples);
}

void Raytracer::SetDof(double focus, double lens)
{
  dofEnabled_ = true;
  dofFocus_ = focus;
  dofLens_ = lens;
}

// fisheye projection
void Raytracer::SetFisheye()
{
  fisheye_ = true;
}

// panorama projection
void Raytracer::SetPanorama()
{
  panorama_ = true;
}

Material Raytracer::CurrentMaterial() const
{
  return Material{currentColor_, currentShininess_, currentRoughness_};
}

void Raytracer::AddSphere(double x, double y, double z, double radius)
{
  spheres_.push_back(Sphere{{x, y, z}, radius, CurrentMaterial()});
}

void Raytracer::AddSun(double x, double y, double z)
{
  suns_.push_back(Sun{{x, y, z}, currentColor_});
}

// takes whatever color is current for bulb
void Raytracer::AddBulb(double x, double y, double z)
{
  bulbs_.push_back(Bulb{{x, y, z}, currentColor_});
}

void Raytracer::AddPlane(double a, double b, double c, double d)
{
  planes_.push_back(Plane{{a, b, c}, d, CurrentMaterial()});
}

void Raytracer::AddVertex(double x, double y, double z)
{
  vertices_.push_back(Vec3{x, y, z});
}

// look up the three vertices and grab the current material
void Raytracer::AddTriangle(int i1, int i2, int i3)
{
  const std::size_t a = ResolveVertexIndex(i1, vertices_.size());
  const std::size_t b = ResolveVertexIndex(i2, vertices_.size());
  const std::size_t c = ResolveVertexIndex(i3, vertices_.size());
  triangles_.push_back(
      Triangle{vertices_[a], vertices_[b], vertices_[c], CurrentMaterial()});
}

void Raytracer::RequireConfigured() const
{
  if (width_ == 0 || height_ == 0 || pixels_.empty())
  {
    throw std::logic_error("png must be configured before rendering");
  }
}

std::optional<Ray> Raytracer::PrimaryRay(double x, double y) const
{
  if (panorama_)
  {
    const double longitude =
        ((x + 0.5) / static_cast<double>(width_) - 0.5) * 2.0 * kPi;
    const double latitude =
        (0.5 - (y + 0.5) / static_cast<double>(height_)) * kPi;
    const double cosLat = std::cos(latitude);
    const Vec3 direction = Normalize(Add(
        Add(Multiply(forward_, cosLat * std::cos(longitude)),
            Multiply(right_, cosLat * std::sin(longitude))),
        Multiply(up_, std::sin(latitude))));
    return Ray{eye_, direction};
  }

  const double maxDim = static_cast<double>(std::max(width_, height_));
  const double sx =
      (2.0 * x - static_cast<double>(width_)) / maxDim;
  const double sy =
      (static_cast<double>(height_) - 2.0 * y) / maxDim;

  if (fisheye_)
  {
    const double radius2 = sx * sx + sy * sy;
    if (radius2 > 1.0)
    {
      return std::nullopt;
    }
    const Vec3 direction = Normalize(Add(
        Add(Multiply(forward_, std::sqrt(1.0 - radius2)),
            Multiply(right_, sx)),
        Multiply(up_, sy)));
    return Ray{eye_, direction};
  }

  const Vec3 direction = Normalize(
      Add(Add(forward_, Multiply(right_, sx)), Multiply(up_, sy)));
  return Ray{eye_, direction};
}

// Find spot the original ray passes through at focus distance, move origin to
// random point on the lens disk, and aim the new ray back at that same spot. 
// Things at focus distance stay sharp, and everything else gets blurry.
Ray Raytracer::ApplyDof(const Ray& ray) const
{
  if (!dofEnabled_ || dofLens_ <= 0.0)
  {
    return ray;
  }

  const Vec3 focusPoint = At(ray, dofFocus_);
  const double angle = RandomDouble() * 2.0 * kPi;
  const double radius = dofLens_ * std::sqrt(RandomDouble());
  const Vec3 offset =
      Add(Multiply(right_, std::cos(angle) * radius),
          Multiply(up_, std::sin(angle) * radius));
  const Vec3 newOrigin = Add(eye_, offset);
  return Ray{newOrigin, Normalize(Subtract(focusPoint, newOrigin))};
}

std::optional<Hit> Raytracer::IntersectScene(const Ray& ray, double tMin,
                                             double tMax) const
{
  std::optional<Hit> closest;
  for (std::size_t i = 0; i < spheres_.size(); ++i)
  {
    const std::optional<double> t =
        IntersectSphere(ray, spheres_[i], tMin, tMax);
    if (t.has_value() && (!closest.has_value() || *t < closest->t))
    {
      closest = Hit{*t, ObjectKind::Sphere, i};
    }
  }
  for (std::size_t i = 0; i < planes_.size(); ++i)
  {
    const std::optional<double> t =
        IntersectPlane(ray, planes_[i], tMin, tMax);
    if (t.has_value() && (!closest.has_value() || *t < closest->t))
    {
      closest = Hit{*t, ObjectKind::Plane, i};
    }
  }
  for (std::size_t i = 0; i < triangles_.size(); ++i)
  {
    const std::optional<double> t =
        IntersectTriangle(ray, triangles_[i], tMin, tMax);
    if (t.has_value() && (!closest.has_value() || *t < closest->t))
    {
      closest = Hit{*t, ObjectKind::Triangle, i};
    }
  }
  return closest;
}

Vec3 Raytracer::NormalAt(const Hit& hit, const Vec3& point) const
{
  switch (hit.kind)
  {
    case ObjectKind::Sphere:
      return Normalize(Subtract(point, spheres_[hit.index].center));
    case ObjectKind::Plane:
      return Normalize(planes_[hit.index].normal);
    case ObjectKind::Triangle:
    {
      const Triangle& tri = triangles_[hit.index];
      return Normalize(
          Cross(Subtract(tri.v1, tri.v0), Subtract(tri.v2, tri.v0)));
    }
  }
  return {0.0, 1.0, 0.0};
}

const Material& Raytracer::MaterialAt(const Hit& hit) const
{
  switch (hit.kind)
  {
    case ObjectKind::Sphere:
      return spheres_[hit.index].material;
    case ObjectKind::Plane:
      return planes_[hit.index].material;
    case ObjectKind::Triangle:
      return triangles_[hit.index].material;
  }
  throw std::logic_error("unknown object kind in MaterialAt");
}

Color Raytracer::ShadeLights(const Vec3& point, const Vec3& normal,
                             const Material& material) const
{
  Color color{0.0, 0.0, 0.0};
  for (const Sun& sun : suns_)
  {
    const Vec3 lightDir = Normalize(sun.direction);
    const double ndotl = Dot(normal, lightDir);
    if (ndotl <= 0.0)
    {
      continue;
    }
    if (IntersectScene(Ray{point, lightDir}, kEpsilon,
                       std::numeric_limits<double>::infinity())
            .has_value())
    {
      continue;
    }
    color = Add(color, Multiply(Multiply(material.color, sun.color), ndotl));
  }

  for (const Bulb& bulb : bulbs_)
  {
    const Vec3 toLight = Subtract(bulb.position, point);
    const double dist2 = Dot(toLight, toLight);
    if (dist2 <= 0.0)
    {
      continue;
    }
    const double dist = std::sqrt(dist2);
    const Vec3 lightDir = Multiply(toLight, 1.0 / dist);
    const double ndotl = Dot(normal, lightDir);
    if (ndotl <= 0.0)
    {
      continue;
    }
    if (IntersectScene(Ray{point, lightDir}, kEpsilon, dist).has_value())
    {
      continue;
    }
    color = Add(color, Multiply(Multiply(material.color, bulb.color),
                                ndotl / dist2));
  }
  return color;
}

Color Raytracer::Trace(const Ray& ray, int depth) const
{
  const std::optional<Hit> hit = IntersectScene(
      ray, kEpsilon, std::numeric_limits<double>::infinity());
  if (!hit.has_value())
  {
    return {0.0, 0.0, 0.0};
  }

  const Vec3 point = At(ray, hit->t);
  Vec3 normal = NormalAt(*hit, point);
  if (Dot(ray.direction, normal) > 0.0)
  {
    normal = Multiply(normal, -1.0);
  }

  const Material& material = MaterialAt(*hit);
  // wobble the normal a little with gaussian noise before
  // lighting or reflecting. Flip it again if the wobble pushed it to face away
  // from the ray.
  if (material.roughness > 0.0)
  {
    normal = Normalize(Add(
        normal, {RandomGaussian(material.roughness),
                 RandomGaussian(material.roughness),
                 RandomGaussian(material.roughness)}));
    if (Dot(ray.direction, normal) > 0.0)
    {
      normal = Multiply(normal, -1.0);
    }
  }

  const Color diffuse = ShadeLights(point, normal, material);
  // if surface is shiny in any channel and we haven't
  // used up our bounces, so shoot a mirror ray and trace it. 
  // A reflection that hits nothing comes back black.
  Color reflected{0.0, 0.0, 0.0};
  const bool shiny = material.shininess[0] != 0.0 ||
                     material.shininess[1] != 0.0 ||
                     material.shininess[2] != 0.0;
  if (shiny && depth < bounces_)
  {
    const Vec3 reflectDir = Normalize(Reflect(ray.direction, normal));
    reflected = Trace(Ray{point, reflectDir}, depth + 1);
  }

  Color result{};
  for (std::size_t i = 0; i < 3; ++i)
  {
    const double shine = material.shininess[i];
    result[i] = shine * reflected[i] + (1.0 - shine) * diffuse[i];
  }
  return result;
}

void Raytracer::WritePixel(unsigned x, unsigned y, const Color& linear,
                           double alpha)
{
  const std::size_t offset =
      (static_cast<std::size_t>(y) * width_ + static_cast<std::size_t>(x)) * 4;

  Color exposed = linear;
  if (exposeEnabled_)
  {
    for (std::size_t i = 0; i < 3; ++i)
    {
      exposed[i] = 1.0 - std::exp(-exposeValue_ * linear[i]);
    }
  }

  pixels_[offset] = ToByte(LinearToSrgb(exposed[0]));
  pixels_[offset + 1] = ToByte(LinearToSrgb(exposed[1]));
  pixels_[offset + 2] = ToByte(LinearToSrgb(exposed[2]));
  pixels_[offset + 3] = ToByte(alpha);
}

void Raytracer::Render()
{
  RequireConfigured();
  for (unsigned y = 0; y < height_; ++y)
  {
    for (unsigned x = 0; x < width_; ++x)
    {
      Color rgbSum{0.0, 0.0, 0.0};
      double alphaSum = 0.0;
      // shoot several rays per pixel, each at a random
      // spot inside the pixel, and average them.
      for (unsigned sample = 0; sample < aaSamples_; ++sample)
      {
        const double sampleX =
            static_cast<double>(x) +
            (aaSamples_ > 1 ? RandomDouble() : 0.0);
        const double sampleY =
            static_cast<double>(y) +
            (aaSamples_ > 1 ? RandomDouble() : 0.0);
        const std::optional<Ray> primary = PrimaryRay(sampleX, sampleY);
        // No ray for this sample since outside the fisheye circle
        if (!primary.has_value())
        {
          continue;
        }
        const Ray ray = ApplyDof(*primary);
        const std::optional<Hit> hit = IntersectScene(
            ray, kEpsilon, std::numeric_limits<double>::infinity());
        if (!hit.has_value())
        {
          continue;
        }
        rgbSum = Add(rgbSum, Trace(ray, 0));
        alphaSum += 1.0;
      }

      const double invSamples = 1.0 / static_cast<double>(aaSamples_);
      WritePixel(x, y, Multiply(rgbSum, invSamples), alphaSum * invSamples);
    }
  }
}

void Raytracer::Save() const
{
  RequireConfigured();
  Image image(width_, height_);
  for (unsigned y = 0; y < height_; ++y)
  {
    for (unsigned x = 0; x < width_; ++x)
    {
      const std::size_t offset =
          (static_cast<std::size_t>(y) * width_ + x) * 4;
      image[y][x].red = pixels_[offset];
      image[y][x].green = pixels_[offset + 1];
      image[y][x].blue = pixels_[offset + 2];
      image[y][x].alpha = pixels_[offset + 3];
    }
  }
  image.save(outputFilename_.c_str());
}

Raytracer RenderFile(const std::string& inputFilename)
{
  std::ifstream input(inputFilename);
  if (!input)
  {
    throw std::runtime_error("could not open input file '" + inputFilename +
                             "'");
  }

  Raytracer raytracer;
  bool sawCommand = false;
  bool configured = false;
  std::string line;
  std::size_t lineNumber = 0;
  while (std::getline(input, line))
  {
    ++lineNumber;
    const std::size_t comment = line.find('#');
    if (comment != std::string::npos)
    {
      line.erase(comment);
    }

    std::istringstream tokens(line);
    std::string command;
    if (!(tokens >> command))
    {
      continue;
    }
    if (!sawCommand && command != "png")
    {
      throw LineError(lineNumber, "png must be the first command");
    }
    sawCommand = true;

    try
    {
      if (command == "png")
      {
        if (configured)
        {
          throw std::invalid_argument("png may only appear once");
        }
        long long width = 0;
        long long height = 0;
        std::string filename;
        if (!(tokens >> width >> height >> filename) || width <= 0 ||
            height <= 0 ||
            width > std::numeric_limits<unsigned>::max() ||
            height > std::numeric_limits<unsigned>::max())
        {
          throw std::invalid_argument(
              "png requires positive unsigned width and height, and filename");
        }
        EnsureNoExtra(tokens, lineNumber);
        raytracer.ConfigureOutput(static_cast<unsigned>(width),
                                  static_cast<unsigned>(height), filename);
        configured = true;
      }
      else if (command == "color")
      {
        double r = 0.0;
        double g = 0.0;
        double b = 0.0;
        if (!(tokens >> r >> g >> b))
        {
          throw std::invalid_argument("color requires r g b");
        }
        EnsureNoExtra(tokens, lineNumber);
        if (!std::isfinite(r) || !std::isfinite(g) || !std::isfinite(b))
        {
          throw std::invalid_argument("color values must be finite");
        }
        raytracer.SetColor(r, g, b);
      }
      else if (command == "shininess")
      {
        std::vector<double> values;
        double value = 0.0;
        while (tokens >> value)
        {
          if (!std::isfinite(value))
          {
            throw std::invalid_argument("shininess values must be finite");
          }
          values.push_back(value);
        }
        if (!tokens.eof())
        {
          throw std::invalid_argument("shininess list contains a non-number");
        }
        if (values.size() == 1)
        {
          raytracer.SetShininess(values[0], values[0], values[0]);
        }
        else if (values.size() == 3)
        {
          raytracer.SetShininess(values[0], values[1], values[2]);
        }
        else
        {
          throw std::invalid_argument("shininess requires 1 or 3 values");
        }
      }
      else if (command == "roughness")
      {
        double sigma = 0.0;
        if (!(tokens >> sigma))
        {
          throw std::invalid_argument("roughness requires sigma");
        }
        EnsureNoExtra(tokens, lineNumber);
        if (!std::isfinite(sigma))
        {
          throw std::invalid_argument("roughness must be finite");
        }
        raytracer.SetRoughness(sigma);
      }
      else if (command == "expose")
      {
        double value = 0.0;
        if (!(tokens >> value))
        {
          throw std::invalid_argument("expose requires v");
        }
        EnsureNoExtra(tokens, lineNumber);
        if (!std::isfinite(value))
        {
          throw std::invalid_argument("expose value must be finite");
        }
        raytracer.SetExpose(value);
      }
      else if (command == "bounces")
      {
        // Reflect elective
        int depth = 0;
        if (!(tokens >> depth))
        {
          throw std::invalid_argument("bounces requires d");
        }
        EnsureNoExtra(tokens, lineNumber);
        raytracer.SetBounces(depth);
      }
      else if (command == "aa")
      {
        long long samples = 0;
        if (!(tokens >> samples) || samples <= 0)
        {
          throw std::invalid_argument("aa requires positive n");
        }
        EnsureNoExtra(tokens, lineNumber);
        raytracer.SetAa(static_cast<unsigned>(samples));
      }
      else if (command == "dof")
      {
        double focus = 0.0;
        double lens = 0.0;
        if (!(tokens >> focus >> lens))
        {
          throw std::invalid_argument("dof requires focus lens");
        }
        EnsureNoExtra(tokens, lineNumber);
        if (!std::isfinite(focus) || !std::isfinite(lens))
        {
          throw std::invalid_argument("dof values must be finite");
        }
        raytracer.SetDof(focus, lens);
      }
      else if (command == "eye")
      {
        double x = 0.0;
        double y = 0.0;
        double z = 0.0;
        if (!(tokens >> x >> y >> z))
        {
          throw std::invalid_argument("eye requires x y z");
        }
        EnsureNoExtra(tokens, lineNumber);
        raytracer.SetEye(x, y, z);
      }
      else if (command == "forward")
      {
        double x = 0.0;
        double y = 0.0;
        double z = 0.0;
        if (!(tokens >> x >> y >> z))
        {
          throw std::invalid_argument("forward requires x y z");
        }
        EnsureNoExtra(tokens, lineNumber);
        raytracer.SetForward(x, y, z);
      }
      else if (command == "up")
      {
        double x = 0.0;
        double y = 0.0;
        double z = 0.0;
        if (!(tokens >> x >> y >> z))
        {
          throw std::invalid_argument("up requires x y z");
        }
        EnsureNoExtra(tokens, lineNumber);
        raytracer.SetUp(x, y, z);
      }
      else if (command == "fisheye")
      {
        EnsureNoExtra(tokens, lineNumber);
        raytracer.SetFisheye();
      }
      else if (command == "panorama")
      {
        EnsureNoExtra(tokens, lineNumber);
        raytracer.SetPanorama();
      }
      else if (command == "sphere")
      {
        double x = 0.0;
        double y = 0.0;
        double z = 0.0;
        double radius = 0.0;
        if (!(tokens >> x >> y >> z >> radius))
        {
          throw std::invalid_argument("sphere requires x y z r");
        }
        EnsureNoExtra(tokens, lineNumber);
        if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z) ||
            !std::isfinite(radius))
        {
          throw std::invalid_argument("sphere values must be finite");
        }
        raytracer.AddSphere(x, y, z, radius);
      }
      else if (command == "sun")
      {
        double x = 0.0;
        double y = 0.0;
        double z = 0.0;
        if (!(tokens >> x >> y >> z))
        {
          throw std::invalid_argument("sun requires x y z");
        }
        EnsureNoExtra(tokens, lineNumber);
        if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z))
        {
          throw std::invalid_argument("sun values must be finite");
        }
        raytracer.AddSun(x, y, z);
      }
      else if (command == "bulb")
      {
        double x = 0.0;
        double y = 0.0;
        double z = 0.0;
        if (!(tokens >> x >> y >> z))
        {
          throw std::invalid_argument("bulb requires x y z");
        }
        EnsureNoExtra(tokens, lineNumber);
        if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z))
        {
          throw std::invalid_argument("bulb values must be finite");
        }
        raytracer.AddBulb(x, y, z);
      }
      else if (command == "plane")
      {
        double a = 0.0;
        double b = 0.0;
        double c = 0.0;
        double d = 0.0;
        if (!(tokens >> a >> b >> c >> d))
        {
          throw std::invalid_argument("plane requires A B C D");
        }
        EnsureNoExtra(tokens, lineNumber);
        if (!std::isfinite(a) || !std::isfinite(b) || !std::isfinite(c) ||
            !std::isfinite(d))
        {
          throw std::invalid_argument("plane values must be finite");
        }
        raytracer.AddPlane(a, b, c, d);
      }
      else if (command == "xyz")
      {
        double x = 0.0;
        double y = 0.0;
        double z = 0.0;
        if (!(tokens >> x >> y >> z))
        {
          throw std::invalid_argument("xyz requires x y z");
        }
        EnsureNoExtra(tokens, lineNumber);
        if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z))
        {
          throw std::invalid_argument("xyz values must be finite");
        }
        raytracer.AddVertex(x, y, z);
      }
      else if (command == "tri")
      {
        int i1 = 0;
        int i2 = 0;
        int i3 = 0;
        if (!(tokens >> i1 >> i2 >> i3))
        {
          throw std::invalid_argument("tri requires i1 i2 i3");
        }
        EnsureNoExtra(tokens, lineNumber);
        raytracer.AddTriangle(i1, i2, i3);
      }
      else
      {
        throw std::invalid_argument("unsupported command '" + command + "'");
      }
    }
    catch (const std::exception& error)
    {
      const std::string prefix = "line " + std::to_string(lineNumber) + ":";
      if (std::string(error.what()).rfind(prefix, 0) == 0)
      {
        throw;
      }
      throw LineError(lineNumber, error.what());
    }
  }

  if (!configured)
  {
    throw std::runtime_error("input file does not contain a png command");
  }
  raytracer.Render();
  raytracer.Save();
  return raytracer;
}

}  // namespace ray
