#include "core/art/image.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <vector>

namespace haganav::core {

namespace {

// The whole pixels a shape touches along one axis: first to last, both
// included. The span is cut to `size` pixels. After wrapping, a longer span
// would visit some pixels twice and paint them darker.
struct PixelSpan {
    int first = 0;
    int last = 0;
};

PixelSpan pixelSpan(float low, float high, int size) {
    const int first = static_cast<int>(std::floor(low));
    const int last = static_cast<int>(std::ceil(high)) - 1;
    return {first, std::min(last, first + size - 1)};
}

// How much of the pixel from p to p + 1 lies between low and high (0 to 1).
float overlap(int p, float low, float high) {
    const auto start = static_cast<float>(p);
    return std::clamp(std::min(start + 1.0F, high) - std::max(start, low), 0.0F, 1.0F);
}

// Move one channel `amount` of the way (0 to 1) from `under` to `over`.
std::uint8_t mixChannel(std::uint8_t under, std::uint8_t over, float amount) {
    const auto from = static_cast<float>(under);
    const auto to = static_cast<float>(over);
    return static_cast<std::uint8_t>(std::lround(from + ((to - from) * amount)));
}

float distanceToSegment(PixelVec p, PixelVec a, PixelVec b) {
    const PixelVec ab{b.x - a.x, b.y - a.y};
    const PixelVec ap{p.x - a.x, p.y - a.y};
    const float lengthSquared = (ab.x * ab.x) + (ab.y * ab.y);
    float t = 0.0F; // how far along the segment the closest point is (0 to 1)
    if (lengthSquared > 0.0F) {
        t = std::clamp(((ap.x * ab.x) + (ap.y * ab.y)) / lengthSquared, 0.0F, 1.0F);
    }
    return std::hypot(ap.x - (ab.x * t), ap.y - (ab.y * t));
}

} // namespace

ImageRgba::ImageRgba(int width, int height, Rgba fill)
    : width_(std::max(width, 1)), height_(std::max(height, 1)),
      pixels_(static_cast<std::size_t>(width_) * static_cast<std::size_t>(height_), fill) {
}

Rgba ImageRgba::at(int x, int y) const {
    return pixels_[indexOf(x, y)];
}

void ImageRgba::blend(int x, int y, Rgba color, float coverage) {
    const float amount = (static_cast<float>(color.a) / 255.0F) * std::clamp(coverage, 0.0F, 1.0F);
    Rgba& pixel = pixels_[indexOf(x, y)];
    pixel.r = mixChannel(pixel.r, color.r, amount);
    pixel.g = mixChannel(pixel.g, color.g, amount);
    pixel.b = mixChannel(pixel.b, color.b, amount);
}

void ImageRgba::setAlpha(int x, int y, std::uint8_t alpha) {
    pixels_[indexOf(x, y)].a = alpha;
}

void ImageRgba::set(int x, int y, Rgba color) {
    pixels_[indexOf(x, y)] = color;
}

std::size_t ImageRgba::indexOf(int x, int y) const {
    // In C++, -1 % 128 is -1, not 127. Adding the size once more and taking
    // % again turns any int into 0 .. size - 1.
    const int wrappedX = ((x % width_) + width_) % width_;
    const int wrappedY = ((y % height_) + height_) % height_;
    return (static_cast<std::size_t>(wrappedY) * static_cast<std::size_t>(width_)) +
           static_cast<std::size_t>(wrappedX);
}

ImageRgba halfSize(const ImageRgba& image) {
    const int width = std::max(image.width() / 2, 1);
    const int height = std::max(image.height() / 2, 1);
    // An image 1 pixel wide or high has no second column or row to average.
    // Then the block reads the same column or row twice.
    const int stepX = image.width() > 1 ? 1 : 0;
    const int stepY = image.height() > 1 ? 1 : 0;
    ImageRgba half(width, height, Rgba{});
    for (int y = 0; y < height; ++y) {
        for (int x = 0; x < width; ++x) {
            const std::array block{image.at(2 * x, 2 * y), image.at((2 * x) + stepX, 2 * y),
                                   image.at(2 * x, (2 * y) + stepY),
                                   image.at((2 * x) + stepX, (2 * y) + stepY)};
            // The average of four bytes, rounded to the nearest whole number.
            // The member pointer picks one channel, so one lambda serves all four.
            const auto average = [&block](std::uint8_t Rgba::* channel) {
                int sum = 2; // half of 4, so the division below rounds
                for (const Rgba& p : block) {
                    sum += p.*channel;
                }
                return static_cast<std::uint8_t>(sum / 4);
            };
            half.set(
                x, y,
                Rgba{average(&Rgba::r), average(&Rgba::g), average(&Rgba::b), average(&Rgba::a)});
        }
    }
    return half;
}

std::vector<ImageRgba> mipChain(const ImageRgba& image, int levels) {
    std::vector<ImageRgba> chain{image};
    for (int i = 1; i < levels; ++i) {
        chain.push_back(halfSize(chain.back()));
    }
    return chain;
}

void fillRect(ImageRgba& image, PixelVec topLeft, PixelVec size, Rgba color) {
    const float right = topLeft.x + size.x;
    const float bottom = topLeft.y + size.y;
    const PixelSpan xs = pixelSpan(topLeft.x, right, image.width());
    const PixelSpan ys = pixelSpan(topLeft.y, bottom, image.height());
    for (int y = ys.first; y <= ys.last; ++y) {
        const float coverY = overlap(y, topLeft.y, bottom);
        for (int x = xs.first; x <= xs.last; ++x) {
            image.blend(x, y, color, overlap(x, topLeft.x, right) * coverY);
        }
    }
}

void fillEllipse(ImageRgba& image, PixelVec center, PixelVec radii, float angle, Rgba color) {
    if (radii.x <= 0.0F || radii.y <= 0.0F) {
        return;
    }
    const float cosA = std::cos(angle);
    const float sinA = std::sin(angle);
    // Half the width and half the height of the box around the turned ellipse.
    const float halfW = std::hypot(radii.x * cosA, radii.y * sinA);
    const float halfH = std::hypot(radii.x * sinA, radii.y * cosA);
    const PixelSpan xs = pixelSpan(center.x - halfW, center.x + halfW, image.width());
    const PixelSpan ys = pixelSpan(center.y - halfH, center.y + halfH, image.height());

    // Test a 4 x 4 grid of points inside each pixel. The share of points
    // inside the ellipse is the pixel's coverage. This softens the edge.
    constexpr int kSamples = 4;
    constexpr float kStep = 1.0F / kSamples;
    for (int y = ys.first; y <= ys.last; ++y) {
        for (int x = xs.first; x <= xs.last; ++x) {
            int inside = 0;
            for (int sy = 0; sy < kSamples; ++sy) {
                for (int sx = 0; sx < kSamples; ++sx) {
                    const float dx = static_cast<float>(x) +
                                     ((static_cast<float>(sx) + 0.5F) * kStep) - center.x;
                    const float dy = static_cast<float>(y) +
                                     ((static_cast<float>(sy) + 0.5F) * kStep) - center.y;
                    // Turn the point back by `angle`, then use the plain ellipse test.
                    const float u = ((dx * cosA) + (dy * sinA)) / radii.x;
                    const float v = ((dy * cosA) - (dx * sinA)) / radii.y;
                    if ((u * u) + (v * v) <= 1.0F) {
                        ++inside;
                    }
                }
            }
            if (inside > 0) {
                image.blend(x, y, color, static_cast<float>(inside) / (kSamples * kSamples));
            }
        }
    }
}

void strokePolyline(ImageRgba& image, std::span<const PixelVec> points, float width, Rgba color) {
    if (points.empty()) {
        return;
    }
    // The box around all points, grown by half the line width plus one pixel.
    PixelVec low = points.front();
    PixelVec high = points.front();
    for (const PixelVec p : points) {
        low = {std::min(low.x, p.x), std::min(low.y, p.y)};
        high = {std::max(high.x, p.x), std::max(high.y, p.y)};
    }
    const float halfWidth = width * 0.5F;
    const float margin = halfWidth + 1.0F;
    const PixelSpan xs = pixelSpan(low.x - margin, high.x + margin, image.width());
    const PixelSpan ys = pixelSpan(low.y - margin, high.y + margin, image.height());

    for (int y = ys.first; y <= ys.last; ++y) {
        for (int x = xs.first; x <= xs.last; ++x) {
            const PixelVec pixelCenter{static_cast<float>(x) + 0.5F, static_cast<float>(y) + 0.5F};
            // The distance to the nearest part of the line. Using the nearest
            // segment (not each segment in turn) paints the joints only once.
            float distance = distanceToSegment(pixelCenter, points.front(), points.front());
            for (std::size_t i = 1; i < points.size(); ++i) {
                distance =
                    std::min(distance, distanceToSegment(pixelCenter, points[i - 1], points[i]));
            }
            // Full paint well inside the line, fading to none over one pixel at its edge.
            const float coverage = std::clamp(halfWidth + 0.5F - distance, 0.0F, 1.0F);
            if (coverage > 0.0F) {
                image.blend(x, y, color, coverage);
            }
        }
    }
}

void speckle(ImageRgba& image, Mulberry32& rng, int count, std::span<const Rgba> colors,
             float minSize, float maxSize) {
    if (colors.empty()) {
        return;
    }
    const auto width = static_cast<float>(image.width());
    const auto height = static_cast<float>(image.height());
    for (int i = 0; i < count; ++i) {
        // One random number per line, so they are always drawn in this order.
        // (See surface_textures.cpp for why the order matters.)
        const Rgba color = colors[rng.below(colors.size())];
        const float size = rng.range(minSize, maxSize);
        const float x = rng.range(0.0F, width);
        const float y = rng.range(0.0F, height);
        fillRect(image, {x, y}, {size, size}, color);
    }
}

} // namespace haganav::core
