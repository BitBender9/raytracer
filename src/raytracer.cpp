#include "raytracer.hpp"

#include "uselibpng.h"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <limits>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <utility>

namespace ray
{
namespace
{

constexpr double kEpsilon = 1e-5;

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
  return static_cast<std::uint8_t>(std::lround(clamped * 255.0));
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
                                      double tMin)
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
  if (t0 > tMin)
  {
    return t0;
  }
  const double t1 = -b + sqrtDisc;
  if (t1 > tMin)
  {
    return t1;
  }
  return std::nullopt;
}

std::optional<Hit> IntersectScene(const std::vector<Sphere>& spheres,
                                  const Ray& ray, double tMin)
{
  std::optional<Hit> closest;
  for (std::size_t i = 0; i < spheres.size(); ++i)
  {
    const std::optional<double> t = IntersectSphere(ray, spheres[i], tMin);
    if (!t.has_value())
    {
      continue;
    }
    if (!closest.has_value() || *t < closest->t)
    {
      closest = Hit{*t, i};
    }
  }
  return closest;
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

void Raytracer::AddSphere(double x, double y, double z, double radius)
{
  spheres_.push_back(Sphere{{x, y, z}, radius, currentColor_});
}

void Raytracer::AddSun(double x, double y, double z)
{
  suns_.push_back(Sun{{x, y, z}, currentColor_});
}

void Raytracer::RequireConfigured() const
{
  if (width_ == 0 || height_ == 0 || pixels_.empty())
  {
    throw std::logic_error("png must be configured before rendering");
  }
}

Ray Raytracer::PrimaryRay(unsigned x, unsigned y) const
{
  const double maxDim = static_cast<double>(std::max(width_, height_));
  const double sx =
      (2.0 * static_cast<double>(x) - static_cast<double>(width_)) / maxDim;
  const double sy =
      (static_cast<double>(height_) - 2.0 * static_cast<double>(y)) / maxDim;
  const Vec3 direction = Normalize(
      Add(Add(forward_, Multiply(right_, sx)), Multiply(up_, sy)));
  return Ray{eye_, direction};
}

Color Raytracer::Shade(const Ray& ray) const
{
  const std::optional<Hit> hit = IntersectScene(spheres_, ray, 0.0);
  if (!hit.has_value())
  {
    return {0.0, 0.0, 0.0};
  }

  const Sphere& sphere = spheres_[hit->sphereIndex];
  const Vec3 point = At(ray, hit->t);
  Vec3 normal = Normalize(Subtract(point, sphere.center));
  if (Dot(ray.direction, normal) > 0.0)
  {
    normal = Multiply(normal, -1.0);
  }

  Color color{0.0, 0.0, 0.0};
  for (const Sun& sun : suns_)
  {
    const Vec3 lightDir = Normalize(sun.direction);
    const double ndotl = Dot(normal, lightDir);
    if (ndotl <= 0.0)
    {
      continue;
    }

    const Ray shadowRay{point, lightDir};
    if (IntersectScene(spheres_, shadowRay, kEpsilon).has_value())
    {
      continue;
    }

    color = Add(color, Multiply(Multiply(sphere.color, sun.color), ndotl));
  }
  return color;
}

void Raytracer::WritePixel(unsigned x, unsigned y, const Color& linear,
                           bool hit)
{
  const std::size_t offset =
      (static_cast<std::size_t>(y) * width_ + static_cast<std::size_t>(x)) * 4;
  if (!hit)
  {
    pixels_[offset] = 0;
    pixels_[offset + 1] = 0;
    pixels_[offset + 2] = 0;
    pixels_[offset + 3] = 0;
    return;
  }

  pixels_[offset] = ToByte(LinearToSrgb(linear[0]));
  pixels_[offset + 1] = ToByte(LinearToSrgb(linear[1]));
  pixels_[offset + 2] = ToByte(LinearToSrgb(linear[2]));
  pixels_[offset + 3] = 255;
}

void Raytracer::Render()
{
  RequireConfigured();
  for (unsigned y = 0; y < height_; ++y)
  {
    for (unsigned x = 0; x < width_; ++x)
    {
      const Ray ray = PrimaryRay(x, y);
      const std::optional<Hit> hit = IntersectScene(spheres_, ray, 0.0);
      if (!hit.has_value())
      {
        WritePixel(x, y, {0.0, 0.0, 0.0}, false);
        continue;
      }
      WritePixel(x, y, Shade(ray), true);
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
