#include "events/roi_intrusion_processor.h"

#include <algorithm>
#include <cmath>
#include <cctype>
#include <stdexcept>
#include <string>
#include <utility>

namespace vision
{
namespace
{

constexpr double kEps = 1e-10;

std::string trim(const std::string& text)
{
    const auto first = text.find_first_not_of(" \t\r\n");
    if (first == std::string::npos)
    {
        return {};
    }

    const auto last = text.find_last_not_of(" \t\r\n");
    return text.substr(first, last - first + 1);
}

bool parseCoordinate(const std::string& text, double& value)
{
    try
    {
        const std::string trimmed = trim(text);
        std::size_t consumed = 0;
        value = std::stod(trimmed, &consumed);
        return consumed == trimmed.size() &&
               std::isfinite(value) && value >= 0.0 && value <= 1.0;
    }
    catch (...)
    {
        return false;
    }
}

double cross(const RoiPoint& a, const RoiPoint& b, const RoiPoint& c)
{
    return (b.x - a.x) * (c.y - a.y) -
           (b.y - a.y) * (c.x - a.x);
}

bool onSegment(const RoiPoint& a, const RoiPoint& b, const RoiPoint& p)
{
    return std::abs(cross(a, b, p)) <= kEps &&
           p.x >= std::min(a.x, b.x) - kEps &&
           p.x <= std::max(a.x, b.x) + kEps &&
           p.y >= std::min(a.y, b.y) - kEps &&
           p.y <= std::max(a.y, b.y) + kEps;
}

int sign(double value)
{
    if (value > kEps)
    {
        return 1;
    }
    if (value < -kEps)
    {
        return -1;
    }
    return 0;
}

bool intersects(
    const RoiPoint& a,
    const RoiPoint& b,
    const RoiPoint& c,
    const RoiPoint& d)
{
    const int o1 = sign(cross(a, b, c));
    const int o2 = sign(cross(a, b, d));
    const int o3 = sign(cross(c, d, a));
    const int o4 = sign(cross(c, d, b));

    if (o1 != o2 && o3 != o4)
    {
        return true;
    }

    return (o1 == 0 && onSegment(a, b, c)) ||
           (o2 == 0 && onSegment(a, b, d)) ||
           (o3 == 0 && onSegment(c, d, a)) ||
           (o4 == 0 && onSegment(c, d, b));
}

bool validatePolygon(const std::vector<RoiPoint>& v, std::string& error)
{
    if (v.size() < 3 || v.size() > 32)
    {
        error = "ROI requires 3..32 vertices";
        return false;
    }

    for (std::size_t i = 0; i < v.size(); ++i)
    {
        const auto& p = v[i];
        if (!std::isfinite(p.x) || !std::isfinite(p.y) ||
            p.x < 0.0 || p.x > 1.0 || p.y < 0.0 || p.y > 1.0)
        {
            error = "ROI coordinates must be in [0,1]";
            return false;
        }

        const auto& next = v[(i + 1) % v.size()];
        if (std::abs(p.x - next.x) <= kEps &&
            std::abs(p.y - next.y) <= kEps)
        {
            error = "ROI has identical neighboring points (do not repeat the first point)";
            return false;
        }
    }

    double twice_area = 0.0;
    for (std::size_t i = 0; i < v.size(); ++i)
    {
        const auto& a = v[i];
        const auto& b = v[(i + 1) % v.size()];
        twice_area += a.x * b.y - b.x * a.y;
    }
    if (std::abs(twice_area) <= 1e-8)
    {
        error = "ROI polygon has zero area";
        return false;
    }

    const auto n = v.size();
    for (std::size_t i = 0; i < n; ++i)
    {
        const auto& a = v[i];
        const auto& b = v[(i + 1) % n];
        for (std::size_t j = i + 1; j < n; ++j)
        {
            // Adjacent edges share a vertex by design.
            if (j == i + 1 || (i == 0 && j == n - 1))
            {
                continue;
            }
            if (intersects(a, b, v[j], v[(j + 1) % n]))
            {
                error = "ROI polygon must not cross itself";
                return false;
            }
        }
    }

    return true;
}

} // namespace

bool parseNormalizedRoiPolygon(
    const std::string& text,
    std::vector<RoiPoint>& vertices,
    std::string& error)
{
    vertices.clear();
    error.clear();

    std::size_t start = 0;
    while (start <= text.size())
    {
        const std::size_t end = text.find(';', start);
        const std::string token = trim(text.substr(
            start, end == std::string::npos ? std::string::npos : end - start));

        const std::size_t comma = token.find(',');
        if (comma == std::string::npos || token.find(',', comma + 1) != std::string::npos)
        {
            error = "ROI point must be x,y; points separated by semicolons";
            vertices.clear();
            return false;
        }

        RoiPoint point;
        if (!parseCoordinate(token.substr(0, comma), point.x) ||
            !parseCoordinate(token.substr(comma + 1), point.y))
        {
            error = "ROI coordinates must be finite numbers in [0,1]";
            vertices.clear();
            return false;
        }

        vertices.push_back(point);
        if (vertices.size() > 32)
        {
            error = "ROI supports at most 32 vertices";
            vertices.clear();
            return false;
        }

        if (end == std::string::npos)
        {
            break;
        }
        start = end + 1;
    }

    if (!validatePolygon(vertices, error))
    {
        vertices.clear();
        return false;
    }
    return true;
}

RoiIntrusionProcessor::RoiIntrusionProcessor(
    std::vector<RoiPoint> vertices,
    PresenceEventConfig confirmation)
    : vertices_(std::move(vertices)), state_(confirmation)
{
    std::string error;
    if (!validatePolygon(vertices_, error))
    {
        throw std::invalid_argument(error);
    }
}

bool RoiIntrusionProcessor::contains(double x, double y) const noexcept
{
    const RoiPoint p{x, y};
    bool inside = false;
    const std::size_t size = vertices_.size();
    for (std::size_t i = 0, j = size - 1; i < size; j = i++)
    {
        const RoiPoint& a = vertices_[j];
        const RoiPoint& b = vertices_[i];
        if (onSegment(a, b, p))
        {
            return true;
        }
        if ((a.y > y) != (b.y > y))
        {
            const double x_cross =
                a.x + (y - a.y) * (b.x - a.x) / (b.y - a.y);
            if (x < x_cross)
            {
                inside = !inside;
            }
        }
    }
    return inside;
}

std::size_t RoiIntrusionProcessor::countPersons(
    const std::vector<PersonBox>& persons,
    int source_width,
    int source_height) const noexcept
{
    if (source_width <= 0 || source_height <= 0)
    {
        return 0;
    }

    std::size_t count = 0;
    for (const auto& person : persons)
    {
        if (person.right <= person.left || person.bottom <= person.top)
        {
            continue;
        }

        // Bottom-center (foot point) in normalized source coordinates.
        const double x =
            (static_cast<double>(person.left) + person.right) * 0.5 /
            static_cast<double>(source_width);
        const double y =
            static_cast<double>(person.bottom) /
            static_cast<double>(source_height);

        if (contains(x, y))
        {
            ++count;
        }
    }
    return count;
}

std::optional<RoiIntrusionEvent> RoiIntrusionProcessor::onInference(
    std::uint64_t inference_id,
    const std::vector<PersonBox>& persons,
    int source_width,
    int source_height)
{
    // Invalid image geometry must not be interpreted as an empty ROI.
    if (source_width <= 0 || source_height <= 0)
    {
        return std::nullopt;
    }

    const std::size_t count = countPersons(persons, source_width, source_height);
    const auto event = state_.onInference(inference_id, count);
    if (!event)
    {
        return std::nullopt;
    }
    return RoiIntrusionEvent{
        event->type == PresenceEventType::PersonAppeared
            ? RoiIntrusionEventType::Entered
            : RoiIntrusionEventType::Cleared,
        event->inference_id,
        event->person_count
    };
}

void RoiIntrusionProcessor::reset() noexcept
{
    state_.reset();
}

bool RoiIntrusionProcessor::isIntruding() const noexcept
{
    return state_.isPresent();
}

} // namespace vision
