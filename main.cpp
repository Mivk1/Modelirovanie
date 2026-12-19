#include <algorithm>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <iostream>
#include <limits>
#include <map>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>
#include <array>
#include <cctype>
#include <cstring>
#include <cstdint>

// 1. Векторная математика
struct Vec3 {
    double x = 0, y = 0, z = 0;
    Vec3() = default;
    Vec3(double x_, double y_, double z_) : x(x_), y(y_), z(z_) {}

    Vec3 operator+(const Vec3& o) const { return { x + o.x, y + o.y, z + o.z }; }
    Vec3 operator-(const Vec3& o) const { return { x - o.x, y - o.y, z - o.z }; }
    Vec3 operator*(double s) const { return { x * s, y * s, z * s }; }
    Vec3 operator/(double s) const { return { x / s, y / s, z / s }; }
    Vec3& operator+=(const Vec3& o) { x += o.x; y += o.y; z += o.z; return *this; }

    double dot(const Vec3& o) const { return x * o.x + y * o.y + z * o.z; }
    Vec3 cross(const Vec3& o) const {
        return { y * o.z - z * o.y, z * o.x - x * o.z, x * o.y - y * o.x };
    }
    double length() const { return std::sqrt(dot(*this)); }
    Vec3 normalized() const {
        double l = length();
        return (l > 1e-12) ? (*this / l) : Vec3{ 0, 0, 0 };
    }
};

// 2. JSON-парсер (без внешних зависимостей)
struct JsonValue {
    enum Type { Null, Bool, Number, String, Array, Object } type = Null;
    bool b = false;
    double num = 0.0;
    std::string str;
    std::vector<JsonValue> arr;
    std::map<std::string, JsonValue> obj;

    const JsonValue& at(const std::string& key) const {
        auto it = obj.find(key);
        if (it == obj.end()) throw std::runtime_error("JSON key not found: " + key);
        return it->second;
    }
    bool has(const std::string& key) const { return obj.find(key) != obj.end(); }
    double asDouble(double def = 0.0) const { return type == Number ? num : def; }
    int asInt(int def = 0) const { return type == Number ? (int)std::round(num) : def; }
    std::string asString(const std::string& def = "") const { return type == String ? str : def; }
};

class JsonParser {
    const std::string& s;
    size_t p = 0;

    void skipWs() {
        while (p < s.size() && (s[p] == ' ' || s[p] == '\n' || s[p] == '\r' || s[p] == '\t')) ++p;
    }
    char peek() { skipWs(); return p < s.size() ? s[p] : '\0'; }
    char get() { skipWs(); return p < s.size() ? s[p++] : '\0'; }

    std::string parseString() {
        if (get() != '"') throw std::runtime_error("Expected '\"'");
        std::string res;
        while (p < s.size() && s[p] != '"') {
            if (s[p] == '\\' && p + 1 < s.size()) {
                ++p;
                char c = s[p++];
                if (c == 'n') res += '\n';
                else if (c == 't') res += '\t';
                else res += c;
            }
            else {
                res += s[p++];
            }
        }
        if (p >= s.size()) throw std::runtime_error("Unterminated string");
        ++p; // closing quote
        return res;
    }

    JsonValue parseValue() {
        char c = peek();
        if (c == '{') return parseObject();
        if (c == '[') return parseArray();
        if (c == '"') {
            JsonValue v; v.type = JsonValue::String; v.str = parseString(); return v;
        }
        if (c == 't' || c == 'f') {
            JsonValue v; v.type = JsonValue::Bool;
            if (s.compare(p, 4, "true") == 0) { v.b = true; p += 4; }
            else if (s.compare(p, 5, "false") == 0) { v.b = false; p += 5; }
            else throw std::runtime_error("Invalid boolean");
            return v;
        }
        if (c == 'n') {
            if (s.compare(p, 4, "null") == 0) { p += 4; return JsonValue(); }
            throw std::runtime_error("Invalid null");
        }
        // number
        size_t start = p;
        if (s[p] == '-') ++p;
        while (p < s.size() && (std::isdigit((unsigned char)s[p]) || s[p] == '.' || s[p] == 'e' || s[p] == 'E' || s[p] == '+' || s[p] == '-')) ++p;
        JsonValue v; v.type = JsonValue::Number;
        v.num = std::stod(s.substr(start, p - start));
        return v;
    }

    JsonValue parseArray() {
        JsonValue v; v.type = JsonValue::Array;
        get(); // '['
        if (peek() == ']') { get(); return v; }
        while (true) {
            v.arr.push_back(parseValue());
            char c = get();
            if (c == ']') break;
            if (c != ',') throw std::runtime_error("Expected ',' or ']' in array");
        }
        return v;
    }

    JsonValue parseObject() {
        JsonValue v; v.type = JsonValue::Object;
        get(); // '{'
        if (peek() == '}') { get(); return v; }
        while (true) {
            skipWs();
            std::string key = parseString();
            if (get() != ':') throw std::runtime_error("Expected ':'");
            v.obj[key] = parseValue();
            char c = get();
            if (c == '}') break;
            if (c != ',') throw std::runtime_error("Expected ',' or '}' in object");
        }
        return v;
    }

public:
    explicit JsonParser(const std::string& str) : s(str) {}
    JsonValue parse() { return parseValue(); }
};

static JsonValue loadJson(const std::string& filename) {
    std::ifstream f(filename);
    if (!f) throw std::runtime_error("Cannot open config: " + filename);
    std::stringstream ss;
    ss << f.rdbuf();
    std::string content = ss.str();
    JsonParser parser(content);
    return parser.parse();
}

// 3. Карта глубины и построение сетки
struct Mesh {
    std::vector<Vec3> vertices;
    std::vector<Vec3> normals;        // нормали в вершинах
    std::vector<std::array<int, 3>> faces; // индексы вершин
};

struct DepthMap {
    int width = 0;
    int height = 0;
    std::vector<double> data;
};

static DepthMap loadDepthMap(const std::string& filename) {
    std::ifstream f(filename, std::ios::binary);
    if (!f) throw std::runtime_error("Cannot open depth map: " + filename);

    // чтение первых 16 байт
    std::vector<char> header(16);
    f.read(header.data(), 16);
    if (!f) throw std::runtime_error("File too small to contain header");

    DepthMap dm;

    // 1: Height и Width — int32_t
    int32_t h1 = 0, w1 = 0;
    std::memcpy(&h1, header.data(), sizeof(h1));
    std::memcpy(&w1, header.data() + sizeof(h1), sizeof(w1));

    bool ok1 = (h1 > 0 && w1 > 0 && (int64_t)h1 * w1 <= 100000000LL);

    // 2: Height и Width — double 
    double h2d = 0, w2d = 0;
    std::memcpy(&h2d, header.data(), sizeof(h2d));
    std::memcpy(&w2d, header.data() + sizeof(h2d), sizeof(w2d));
    int32_t h2 = (int32_t)std::llround(h2d);
    int32_t w2 = (int32_t)std::llround(w2d);

    bool ok2 = (h2 > 0 && w2 > 0 && (int64_t)h2 * w2 <= 100000000LL);

    int32_t h = 0, w = 0;
    size_t headerSize = 0;

    if (ok1) {
        h = h1; w = w1; headerSize = 8;
        std::cout << "Header format: int32\n";
    }
    else if (ok2) {
        h = h2; w = w2; headerSize = 16;
        std::cout << "Header format: double\n";
    }
    else {
        throw std::runtime_error("Invalid depth map header (neither int nor double format)");
    }

    dm.height = h;
    dm.width = w;
    dm.data.resize((size_t)h * (size_t)w);

    // начало данных, чтение массива double
    f.seekg((std::streamoff)headerSize, std::ios::beg);
    f.read(reinterpret_cast<char*>(dm.data.data()), dm.data.size() * sizeof(double));

    if (!f) throw std::runtime_error("Unexpected EOF while reading depth map data");

    return dm;
}

static Mesh buildMeshFromDepth(const DepthMap& dm, bool normalizeMesh, double userScale) {
    Mesh mesh;
    int W = dm.width, H = dm.height;

    std::vector<int> vid((size_t)W * H, -1);

    // вершины только для ненулевой глубины
    for (int i = 0; i < H; ++i) {
        for (int j = 0; j < W; ++j) {
            double z = dm.data[(size_t)i * W + j];
            if (std::abs(z) < 1e-12) continue; // 0 — фон

            Vec3 p;
            p.x = (double)j;
            p.y = (double)(-i); // ось Y вверх
            p.z = z;

            vid[(size_t)i * W + j] = (int)mesh.vertices.size();
            mesh.vertices.push_back(p);
        }
    }

    // Центрирование и масштабирование под камеру по умолчанию
    if (normalizeMesh && !mesh.vertices.empty()) {
        Vec3 minV(1e30, 1e30, 1e30), maxV(-1e30, -1e30, -1e30);
        for (const auto& v : mesh.vertices) {
            minV.x = std::min(minV.x, v.x); maxV.x = std::max(maxV.x, v.x);
            minV.y = std::min(minV.y, v.y); maxV.y = std::max(maxV.y, v.y);
            minV.z = std::min(minV.z, v.z); maxV.z = std::max(maxV.z, v.z);
        }
        Vec3 center = (minV + maxV) * 0.5;
        double maxDim = std::max({ maxV.x - minV.x, maxV.y - minV.y, maxV.z - minV.z, 1e-6 });
        double scale = (2.0 / maxDim) * userScale;
        for (auto& v : mesh.vertices) {
            v = (v - center) * scale;
        }
    }

    // Триангуляция регулярной сетки
    auto getVid = [&](int i, int j) -> int {
        if (i < 0 || i >= H || j < 0 || j >= W) return -1;
        return vid[(size_t)i * W + j];
        };

    for (int i = 0; i < H - 1; ++i) {
        for (int j = 0; j < W - 1; ++j) {
            int v00 = getVid(i, j);
            int v10 = getVid(i, j + 1);
            int v01 = getVid(i + 1, j);
            int v11 = getVid(i + 1, j + 1);

            if (v00 >= 0 && v10 >= 0 && v11 >= 0)
                mesh.faces.push_back({ v00, v10, v11 });
            if (v00 >= 0 && v11 >= 0 && v01 >= 0)
                mesh.faces.push_back({ v00, v11, v01 });
        }
    }

    // Вычисление нормалей: усреднение по смежным граням
    std::vector<Vec3> accum(mesh.vertices.size(), Vec3{ 0, 0, 0 });
    for (const auto& f : mesh.faces) {
        const Vec3& a = mesh.vertices[f[0]];
        const Vec3& b = mesh.vertices[f[1]];
        const Vec3& c = mesh.vertices[f[2]];
        Vec3 n = (b - a).cross(c - a).normalized();
        // Гарантируем ориентацию нормали к наблюдателю (+Z)
        if (n.z < 0) n = n * -1.0;
        accum[f[0]] += n;
        accum[f[1]] += n;
        accum[f[2]] += n;
    }
    mesh.normals.resize(mesh.vertices.size());
    for (size_t i = 0; i < mesh.vertices.size(); ++i) {
        mesh.normals[i] = accum[i].normalized();
        if (mesh.normals[i].length() < 1e-9) mesh.normals[i] = { 0, 0, 1 };
    }

    return mesh;
}

// 4. Модели отражения
struct MaterialParams {
    std::string type = "phong_blinn";
    Vec3 ambient{ 0.1, 0.1, 0.1 };
    Vec3 diffuseColor{ 0.8, 0.8, 0.8 };
    Vec3 specularColor{ 1.0, 1.0, 1.0 };
    double kd = 0.8;
    double ks = 0.4;
    double shininess = 64.0;
    double roughness = 0.25;
    double fresnelF0 = 0.04;
};

static Vec3 evalLambert(const Vec3& N, const Vec3& L, const MaterialParams& m, double intensity) {
    double ndotl = std::max(0.0, N.dot(L));
    return m.ambient + m.diffuseColor * (m.kd * ndotl * intensity);
}

static Vec3 evalPhongBlinn(const Vec3& N, const Vec3& L, const Vec3& V, const MaterialParams& m, double intensity) {
    double ndotl = std::max(0.0, N.dot(L));
    Vec3 H = (L + V).normalized();
    double ndoth = std::max(0.0, N.dot(H));
    double spec = (ndoth > 0.0) ? std::pow(ndoth, m.shininess) : 0.0;

    Vec3 diff = m.diffuseColor * (m.kd * ndotl * intensity);
    Vec3 sp = m.specularColor * (m.ks * spec * intensity);
    return m.ambient + diff + sp;
}

static double beckmannD(double ndoth, double m) {
    if (ndoth <= 1e-6) return 0.0;
    double m2 = std::max(1e-6, m * m);
    double ndoth2 = ndoth * ndoth;
    double tan2 = (1.0 - ndoth2) / std::max(1e-6, ndoth2);
    return std::exp(-tan2 / m2) / (3.141592653589793 * m2 * ndoth2 * ndoth2);
}

static double schlickG1(double ndotx, double k) {
    return ndotx / std::max(1e-6, ndotx * (1.0 - k) + k);
}

static Vec3 evalTorranceSparrow(const Vec3& N, const Vec3& L, const Vec3& V, const MaterialParams& m, double intensity) {
    double ndotl = std::max(0.0, N.dot(L));
    double ndotv = std::max(0.0, N.dot(V));
    if (ndotl <= 0.0 || ndotv <= 0.0) return m.ambient;

    Vec3 H = (L + V).normalized();
    double ndoth = std::max(0.0, N.dot(H));
    double vdoth = std::max(0.0, V.dot(H));

    double D = beckmannD(ndoth, m.roughness);
    double k = std::sqrt(std::max(1e-4, m.roughness) * 0.5);
    double G = schlickG1(ndotl, k) * schlickG1(ndotv, k);
    double F = m.fresnelF0 + (1.0 - m.fresnelF0) * std::pow(1.0 - vdoth, 5.0);

    double spec = (D * G * F) / (4.0 * ndotv * ndotl + 1e-6);
    Vec3 diff = m.diffuseColor * (m.kd * ndotl * intensity);
    Vec3 sp = m.specularColor * (spec * m.ks * intensity * 4.0);
    return m.ambient + diff + sp;
}

static Vec3 shadePixel(const Vec3& N, const Vec3& P, const Vec3& camPos,
    const Vec3& lightDir, double lightIntensity, const MaterialParams& mat) {
    Vec3 V = (camPos - P).normalized();
    if (mat.type == "lambert") return evalLambert(N, lightDir, mat, lightIntensity);
    if (mat.type == "phong_blinn") return evalPhongBlinn(N, lightDir, V, mat, lightIntensity);
    return evalTorranceSparrow(N, lightDir, V, mat, lightIntensity);
}

// 5. Рендеринг в BMP
struct Camera {
    Vec3 position{ 0, 0, 3 };
    Vec3 target{ 0, 0, 0 };
    Vec3 up{ 0, 1, 0 };
    double fovDeg = 45.0;
    double nearPlane = 0.1;
    double farPlane = 100.0;
};

struct ProjectedVertex {
    double sx, sy; // экранные координаты
    double viewZ;  // глубина в пространстве камеры
};

static ProjectedVertex projectPoint(const Vec3& p, const Camera& cam, int width, int height,
    const Vec3& right, const Vec3& up, const Vec3& forward) {
    Vec3 rel = p - cam.position;
    double xCam = rel.dot(right);
    double yCam = rel.dot(up);
    double zCam = rel.dot(forward); // вперёд > 0

    double fovRad = cam.fovDeg * 3.141592653589793 / 180.0;
    double f = 1.0 / std::tan(fovRad * 0.5);
    double aspect = (double)width / (double)height;

    double ndcX = (xCam * f / aspect) / std::max(1e-6, zCam);
    double ndcY = (yCam * f) / std::max(1e-6, zCam);

    ProjectedVertex pv;
    pv.sx = (ndcX * 0.5 + 0.5) * width;
    pv.sy = (1.0 - (ndcY * 0.5 + 0.5)) * height;
    pv.viewZ = zCam;
    return pv;
}

static void writeBMP(const std::string& filename, int width, int height, const std::vector<uint8_t>& rgb) {
    int rowSize = (width * 3 + 3) & ~3;
    int dataSize = rowSize * height;
    int fileSize = 54 + dataSize;

    std::ofstream f(filename, std::ios::binary);
    if (!f) throw std::runtime_error("Cannot write BMP: " + filename);

    uint8_t header[54] = { 0 };
    header[0] = 'B'; header[1] = 'M';
    *(int32_t*)&header[2] = fileSize;
    *(int32_t*)&header[10] = 54;
    *(int32_t*)&header[14] = 40;
    *(int32_t*)&header[18] = width;
    *(int32_t*)&header[22] = height;
    *(int16_t*)&header[26] = 1;
    *(int16_t*)&header[28] = 24;
    *(int32_t*)&header[34] = dataSize;

    f.write((char*)header, 54);

    std::vector<uint8_t> row(rowSize, 0);
    for (int y = height - 1; y >= 0; --y) {
        for (int x = 0; x < width; ++x) {
            int idx = (y * width + x) * 3;
            row[x * 3 + 0] = rgb[idx + 2]; // B
            row[x * 3 + 1] = rgb[idx + 1]; // G
            row[x * 3 + 2] = rgb[idx + 0]; // R
        }
        f.write((char*)row.data(), rowSize);
    }
}

static void renderMeshToBMP(const Mesh& mesh, const Camera& cam, const Vec3& lightDir,
    double lightIntensity, const MaterialParams& mat,
    int width, int height, const Vec3& bgColor, double gamma,
    const std::string& bmpFile) {
    std::vector<uint8_t> image((size_t)width * height * 3);
    for (int i = 0; i < width * height; ++i) {
        image[i * 3 + 0] = (uint8_t)std::clamp(bgColor.x * 255.0, 0.0, 255.0);
        image[i * 3 + 1] = (uint8_t)std::clamp(bgColor.y * 255.0, 0.0, 255.0);
        image[i * 3 + 2] = (uint8_t)std::clamp(bgColor.z * 255.0, 0.0, 255.0);
    }

    std::vector<double> zbuf((size_t)width * height, std::numeric_limits<double>::infinity());

    Vec3 forward = (cam.target - cam.position).normalized();
    Vec3 right = forward.cross(cam.up).normalized();
    Vec3 up = right.cross(forward).normalized();

    std::vector<ProjectedVertex> proj(mesh.vertices.size());
    for (size_t i = 0; i < mesh.vertices.size(); ++i) {
        proj[i] = projectPoint(mesh.vertices[i], cam, width, height, right, up, forward);
    }

    for (const auto& f : mesh.faces) {
        const Vec3& p0 = mesh.vertices[f[0]];
        const Vec3& p1 = mesh.vertices[f[1]];
        const Vec3& p2 = mesh.vertices[f[2]];

        ProjectedVertex v0 = proj[f[0]], v1 = proj[f[1]], v2 = proj[f[2]];
        if (v0.viewZ < cam.nearPlane || v1.viewZ < cam.nearPlane || v2.viewZ < cam.nearPlane)
            continue;
        if (v0.viewZ > cam.farPlane || v1.viewZ > cam.farPlane || v2.viewZ > cam.farPlane)
            continue;

        double area = (v1.sx - v0.sx) * (v2.sy - v0.sy) - (v2.sx - v0.sx) * (v1.sy - v0.sy);
        if (std::abs(area) < 1e-9) continue;

        int minX = std::max(0, (int)std::floor(std::min({ v0.sx, v1.sx, v2.sx })));
        int maxX = std::min(width - 1, (int)std::ceil(std::max({ v0.sx, v1.sx, v2.sx })));
        int minY = std::max(0, (int)std::floor(std::min({ v0.sy, v1.sy, v2.sy })));
        int maxY = std::min(height - 1, (int)std::ceil(std::max({ v0.sy, v1.sy, v2.sy })));

        for (int y = minY; y <= maxY; ++y) {
            for (int x = minX; x <= maxX; ++x) {
                double px = x + 0.5;
                double py = y + 0.5;

                double w0 = ((v1.sx - px) * (v2.sy - py) - (v2.sx - px) * (v1.sy - py)) / area;
                double w1 = ((v2.sx - px) * (v0.sy - py) - (v0.sx - px) * (v2.sy - py)) / area;
                double w2 = 1.0 - w0 - w1;

                if (w0 < 0 || w1 < 0 || w2 < 0) continue;

                double invZ = w0 / v0.viewZ + w1 / v1.viewZ + w2 / v2.viewZ;
                double z = 1.0 / invZ;
                int idx = y * width + x;
                if (z >= zbuf[idx]) continue;

                zbuf[idx] = z;

                // Перспективно-корректная интерполяция нормали и позиции
                double iw0 = (w0 / v0.viewZ) * z;
                double iw1 = (w1 / v1.viewZ) * z;
                double iw2 = (w2 / v2.viewZ) * z;

                Vec3 N = (mesh.normals[f[0]] * iw0 + mesh.normals[f[1]] * iw1 + mesh.normals[f[2]] * iw2).normalized();
                Vec3 P = p0 * iw0 + p1 * iw1 + p2 * iw2;

                Vec3 color = shadePixel(N, P, cam.position, lightDir, lightIntensity, mat);

                auto toByte = [&](double c) {
                    c = std::max(0.0, c);
                    c = std::pow(c, 1.0 / gamma);
                    return (uint8_t)std::clamp(c * 255.0, 0.0, 255.0);
                    };

                image[idx * 3 + 0] = toByte(color.x);
                image[idx * 3 + 1] = toByte(color.y);
                image[idx * 3 + 2] = toByte(color.z);
            }
        }
    }

    writeBMP(bmpFile, width, height, image);
}

// 6. Экспорт оболочки (OBJ, STL ASCII, PLY ASCII, AMF XML)
static void exportOBJ(const Mesh& mesh, const std::string& filename) {
    std::ofstream f(filename);
    f << "# Exported from Lab4 C++\n";
    for (const auto& v : mesh.vertices)
        f << "v " << v.x << " " << v.y << " " << v.z << "\n";
    for (const auto& n : mesh.normals)
        f << "vn " << n.x << " " << n.y << " " << n.z << "\n";
    for (const auto& t : mesh.faces)
        f << "f " << t[0] + 1 << "//" << t[0] + 1 << " "
        << t[1] + 1 << "//" << t[1] + 1 << " "
        << t[2] + 1 << "//" << t[2] + 1 << "\n";
}

static void exportSTL(const Mesh& mesh, const std::string& filename) {
    std::ofstream f(filename);
    f << "solid lab4_mesh\n";
    for (const auto& t : mesh.faces) {
        const Vec3& a = mesh.vertices[t[0]];
        const Vec3& b = mesh.vertices[t[1]];
        const Vec3& c = mesh.vertices[t[2]];
        Vec3 n = (b - a).cross(c - a).normalized();
        f << "  facet normal " << n.x << " " << n.y << " " << n.z << "\n";
        f << "    outer loop\n";
        f << "      vertex " << a.x << " " << a.y << " " << a.z << "\n";
        f << "      vertex " << b.x << " " << b.y << " " << b.z << "\n";
        f << "      vertex " << c.x << " " << c.y << " " << c.z << "\n";
        f << "    endloop\n";
        f << "  endfacet\n";
    }
    f << "endsolid lab4_mesh\n";
}

static void exportPLY(const Mesh& mesh, const std::string& filename) {
    std::ofstream f(filename);
    f << "ply\nformat ascii 1.0\n";
    f << "element vertex " << mesh.vertices.size() << "\n";
    f << "property float x\nproperty float y\nproperty float z\n";
    f << "property float nx\nproperty float ny\nproperty float nz\n";
    f << "element face " << mesh.faces.size() << "\n";
    f << "property list uchar int vertex_indices\nend_header\n";
    for (size_t i = 0; i < mesh.vertices.size(); ++i) {
        const auto& v = mesh.vertices[i];
        const auto& n = mesh.normals[i];
        f << v.x << " " << v.y << " " << v.z << " " << n.x << " " << n.y << " " << n.z << "\n";
    }
    for (const auto& t : mesh.faces)
        f << "3 " << t[0] << " " << t[1] << " " << t[2] << "\n";
}

static void exportAMF(const Mesh& mesh, const std::string& filename) {
    std::ofstream f(filename);
    f << "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<amf unit=\"millimeter\">\n<object id=\"1\">\n<mesh>\n<vertices>\n";
    for (size_t i = 0; i < mesh.vertices.size(); ++i) {
        f << "  <vertex id=\"" << i << "\"><coordinates><x>" << mesh.vertices[i].x
            << "</x><y>" << mesh.vertices[i].y << "</y><z>" << mesh.vertices[i].z
            << "</z></coordinates></vertex>\n";
    }
    f << "</vertices>\n<triangles>\n";
    for (size_t i = 0; i < mesh.faces.size(); ++i) {
        f << "  <triangle><v1>" << mesh.faces[i][0] << "</v1><v2>" << mesh.faces[i][1]
            << "</v2><v3>" << mesh.faces[i][2] << "</v3></triangle>\n";
    }
    f << "</triangles>\n</mesh>\n</object>\n</amf>\n";
}

// 7. main
int main(int argc, char** argv) {
    try {
        std::string configPath = (argc > 1) ? argv[1] : "config.json";
        JsonValue cfg = loadJson(configPath);

        std::string depthFile = cfg.at("input").at("file_name").asString();
        bool normalizeMesh = cfg.at("input").has("normalize_mesh")
            ? cfg.at("input").at("normalize_mesh").b : true;
        double scale = cfg.at("input").has("scale") ? cfg.at("input").at("scale").asDouble(1.0) : 1.0;

        std::cout << "Loading depth map: " << depthFile << "...\n";
        DepthMap dm = loadDepthMap(depthFile);
        std::cout << "Loaded " << dm.width << "x" << dm.height << " depth map.\n";

        Mesh mesh = buildMeshFromDepth(dm, normalizeMesh, scale);
        std::cout << "Mesh vertices: " << mesh.vertices.size()
            << ", faces: " << mesh.faces.size() << "\n";

        // Параметры материала и модели отражения
        const auto& rm = cfg.at("reflection_model");
        MaterialParams mat;
        mat.type = rm.at("type").asString("phong_blinn");
        mat.ambient = Vec3(rm.at("ambient").asDouble(0.1),
            rm.at("ambient").asDouble(0.1),
            rm.at("ambient").asDouble(0.1));
        mat.kd = rm.at("kd").asDouble(0.8);
        mat.ks = rm.at("ks").asDouble(0.4);
        mat.shininess = rm.at("shininess").asDouble(64.0);
        mat.roughness = rm.at("roughness").asDouble(0.25);
        mat.fresnelF0 = rm.at("fresnel_f0").asDouble(0.04);

        auto readColor = [](const JsonValue& arr, Vec3 def) {
            if (arr.type != JsonValue::Array || arr.arr.size() < 3) return def;
            return Vec3(arr.arr[0].asDouble(), arr.arr[1].asDouble(), arr.arr[2].asDouble());
            };
        mat.diffuseColor = readColor(rm.at("diffuse_color"), { 0.8, 0.8, 0.8 });
        mat.specularColor = readColor(rm.at("specular_color"), { 1.0, 1.0, 1.0 });

        // Свет
        const auto& light = cfg.at("light");
        Vec3 lightDir = readColor(light.at("direction"), { 0.5, 0.6, 0.8 }).normalized();
        double lightIntensity = light.at("intensity").asDouble(1.0);

        // Камера
        const auto& camCfg = cfg.at("camera");
        Camera cam;
        cam.position = readColor(camCfg.at("position"), { 0, 0, 3.2 });
        cam.target = readColor(camCfg.at("target"), { 0, 0, 0 });
        cam.up = readColor(camCfg.at("up"), { 0, 1, 0 });
        cam.fovDeg = camCfg.at("fov_deg").asDouble(45.0);
        cam.nearPlane = camCfg.at("near").asDouble(0.1);
        cam.farPlane = camCfg.at("far").asDouble(100.0);

        // Рендер
        const auto& rCfg = cfg.at("render");
        std::string bmpFile = rCfg.at("bmp_file_name").asString("render.bmp");
        int rw = rCfg.at("width").asInt(800);
        int rh = rCfg.at("height").asInt(600);
        Vec3 bg = readColor(rCfg.at("background"), { 0.08, 0.08, 0.1 });
        double gamma = rCfg.at("gamma").asDouble(2.2);

        renderMeshToBMP(mesh, cam, lightDir, lightIntensity, mat, rw, rh, bg, gamma, bmpFile);
        std::cout << "Saved BMP: " << bmpFile << "\n";

        // Экспорт оболочки
        const auto& outCfg = cfg.at("output");
        std::string outFile = outCfg.at("file_name").asString("out.obj");
        std::string outFmt = outCfg.at("format").asString("obj");

        if (outFmt == "obj") exportOBJ(mesh, outFile);
        else if (outFmt == "stl") exportSTL(mesh, outFile);
        else if (outFmt == "ply") exportPLY(mesh, outFile);
        else if (outFmt == "amf") exportAMF(mesh, outFile);
        else throw std::runtime_error("Unsupported output format: " + outFmt);

        std::cout << "Exported mesh: " << outFile << " (" << outFmt << ")\n";
    }
    catch (const std::exception& e) {
        std::cerr << "Error: " << e.what() << "\n";
        return 1;
    }
    return 0;
}