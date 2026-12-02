#include "PanoCore.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <limits>
#include <sstream>
#include <thread>

namespace panocore
{

double norm(const Vec3& a)
{
	return std::sqrt(dot(a, a));
}

void rotationZYX(double rx, double ry, double rz, double R[9])
{
	const double cx = std::cos(rx), sx = std::sin(rx);
	const double cy = std::cos(ry), sy = std::sin(ry);
	const double cz = std::cos(rz), sz = std::sin(rz);
	// Rz * Ry * Rx
	R[0] = cz * cy;
	R[1] = cz * sy * sx - sz * cx;
	R[2] = cz * sy * cx + sz * sx;
	R[3] = sz * cy;
	R[4] = sz * sy * sx + cz * cx;
	R[5] = sz * sy * cx - cz * sx;
	R[6] = -sy;
	R[7] = cy * sx;
	R[8] = cy * cx;
}

namespace
{
std::string trim(const std::string& s)
{
	size_t a = 0, b = s.size();
	while (a < b && std::isspace(static_cast<unsigned char>(s[a])))
		++a;
	while (b > a && std::isspace(static_cast<unsigned char>(s[b - 1])))
		--b;
	return s.substr(a, b - a);
}

std::string lower(std::string s)
{
	for (char& c : s)
		c = char(std::tolower(static_cast<unsigned char>(c)));
	return s;
}

std::vector<std::string> splitLine(const std::string& line)
{
	std::vector<std::string> out;
	const char sep = line.find(';') != std::string::npos && line.find(',') == std::string::npos ? ';' : ',';
	std::string cur;
	for (char c : line)
	{
		if (c == sep)
		{
			out.push_back(trim(cur));
			cur.clear();
		}
		else if (c != '\r')
			cur += c;
	}
	out.push_back(trim(cur));
	return out;
}

bool toDouble(const std::string& s, double& v)
{
	if (s.empty())
		return false;
	char* end = nullptr;
	v = std::strtod(s.c_str(), &end);
	return end && *end == '\0' && std::isfinite(v);
}

double wrapPi(double a)
{
	while (a > kPi)
		a -= 2 * kPi;
	while (a < -kPi)
		a += 2 * kPi;
	return a;
}
} // namespace

bool parseCameraCsv(const std::string& text, std::vector<Station>& out, std::string& err)
{
	out.clear();
	std::istringstream in(text);
	std::string line;
	// hlavička (prvý neprázdny riadok)
	std::vector<std::string> head;
	while (std::getline(in, line))
	{
		if (!trim(line).empty())
		{
			head = splitLine(line);
			break;
		}
	}
	if (head.empty())
	{
		err = "prázdny súbor";
		return false;
	}
	if (head[0].size() >= 3 && static_cast<unsigned char>(head[0][0]) == 0xEF) // UTF-8 BOM
		head[0] = head[0].substr(3);
	auto col = [&head](std::initializer_list<const char*> names) {
		for (const char* n : names)
			for (size_t i = 0; i < head.size(); ++i)
			{
				std::string h = lower(head[i]);
				const size_t par = h.find('(');
				if (par != std::string::npos)
					h = trim(h.substr(0, par));
				if (h == n)
					return int(i);
			}
		return -1;
	};
	const int cIdx = col({"index", "id"}), cT = col({"timestamp", "time", "gps_time"}), cF = col({"file", "filename", "image"});
	const int cX = col({"x"}), cY = col({"y"}), cZ = col({"z"});
	const int cRX = col({"rot_x", "roll"}), cRY = col({"rot_y", "pitch"}), cRZ = col({"rot_z", "yaw", "heading"});
	if (cF < 0 || cX < 0 || cY < 0 || cZ < 0 || cRX < 0 || cRY < 0 || cRZ < 0)
	{
		err = "chýbajú stĺpce file, x, y, z, rot_x, rot_y, rot_z (súbor camera.csv z OmniSLAM Mapper)";
		return false;
	}
	int row = 0;
	while (std::getline(in, line))
	{
		if (trim(line).empty())
			continue;
		++row;
		const std::vector<std::string> f = splitLine(line);
		auto get = [&f](int c, double& v) { return c >= 0 && c < int(f.size()) && toDouble(f[size_t(c)], v); };
		Station s;
		double idx = row - 1;
		if (cIdx >= 0)
			get(cIdx, idx);
		s.index = int(idx);
		if (cT >= 0)
			get(cT, s.time);
		if (cF >= int(f.size()) || f[size_t(cF)].empty())
			continue;
		s.file = f[size_t(cF)];
		if (!get(cX, s.C[0]) || !get(cY, s.C[1]) || !get(cZ, s.C[2]) || !get(cRX, s.rot[0]) || !get(cRY, s.rot[1]) || !get(cRZ, s.rot[2]))
			continue;
		rotationZYX(s.rot[0], s.rot[1], s.rot[2], s.R);
		out.push_back(s);
	}
	if (out.empty())
	{
		err = "žiadne platné riadky";
		return false;
	}
	std::stable_sort(out.begin(), out.end(), [](const Station& a, const Station& b) { return a.time < b.time; });
	return true;
}

void dirToPano(const Vec3& d, double W, double H, double& u, double& v)
{
	const double lon = std::atan2(-d[1], -d[0]);
	const double lat = std::atan2(d[2], std::hypot(d[0], d[1]));
	u = (0.5 - lon / (2 * kPi)) * W;
	v = (0.5 - lat / kPi) * H;
}

Vec3 panoToDir(double u, double v, double W, double H)
{
	const double lon = (0.5 - u / W) * 2 * kPi;
	const double lat = (0.5 - v / H) * kPi;
	return {-std::cos(lat) * std::cos(lon), -std::cos(lat) * std::sin(lon), std::sin(lat)};
}

Vec3 View::forward() const
{
	return {std::cos(pitch) * std::cos(yaw), std::cos(pitch) * std::sin(yaw), std::sin(pitch)};
}
Vec3 View::right() const
{
	return {std::sin(yaw), -std::cos(yaw), 0.0};
}
Vec3 View::up() const
{
	return cross(right(), forward());
}
Vec3 View::ray(double px, double py) const
{
	const double t = std::tan(fov / 2), hh = h / 2.0;
	const double x = (px - w / 2.0) / hh * t, y = (hh - py) / hh * t;
	return add(forward(), add(mul(right(), x), mul(up(), y)));
}
bool View::project(const Vec3& d, double& px, double& py, double nearZ) const
{
	const double z = dot(d, forward());
	if (z < nearZ)
		return false;
	const double t = std::tan(fov / 2), hh = h / 2.0;
	px = w / 2.0 + dot(d, right()) / z / t * hh;
	py = hh - dot(d, up()) / z / t * hh;
	return true;
}
double View::radPerPixel() const
{
	return 2 * std::tan(fov / 2) / std::max(1, h);
}

namespace
{
inline uint32_t lerpPix(uint32_t a, uint32_t b, uint32_t c, uint32_t d, float fx, float fy)
{
	auto ch = [&](int s) {
		const float A = float((a >> s) & 255), B = float((b >> s) & 255), C = float((c >> s) & 255), D = float((d >> s) & 255);
		const float top = A + (B - A) * fx, bot = C + (D - C) * fx;
		return uint32_t(top + (bot - top) * fy + 0.5f) & 255u;
	};
	return 0xFF000000u | (ch(16) << 16) | (ch(8) << 8) | ch(0);
}

template <class F> void parallelRows(int rows, int threads, F&& body)
{
	const int nt = std::max(1, std::min(threads, rows));
	if (nt == 1)
	{
		body(0, rows);
		return;
	}
	std::vector<std::thread> pool;
	const int per = (rows + nt - 1) / nt;
	for (int t = 0; t < nt; ++t)
	{
		const int a = t * per, b = std::min(rows, a + per);
		if (a < b)
			pool.emplace_back([&body, a, b]() { body(a, b); });
	}
	for (auto& th : pool)
		th.join();
}
} // namespace

void renderView(const PanoImage& img, const Station& st, const View& view, uint32_t* out, int outStride, int threads)
{
	if (!img.px || img.W <= 1 || img.H <= 1 || view.w <= 0 || view.h <= 0)
		return;
	const Vec3 f = view.forward(), r = view.right(), u = view.up();
	// smerové vektory v súradniciach kamery: ray = f + x r + y u  ->  R^T ray = F + x Rr + y Ru
	const Vec3 F = toCamera(st.R, f), Rr = toCamera(st.R, r), Ru = toCamera(st.R, u);
	const double t = std::tan(view.fov / 2), hh = view.h / 2.0;
	const double W = img.W, H = img.H;
	parallelRows(view.h, threads, [&](int y0, int y1) {
		for (int py = y0; py < y1; ++py)
		{
			const double y = (hh - (py + 0.5)) / hh * t;
			const Vec3 base = add(F, mul(Ru, y));
			uint32_t* row = out + size_t(py) * size_t(outStride);
			for (int pxi = 0; pxi < view.w; ++pxi)
			{
				const double x = ((pxi + 0.5) - view.w / 2.0) / hh * t;
				const double dx = base[0] + Rr[0] * x, dy = base[1] + Rr[1] * x, dz = base[2] + Rr[2] * x;
				const double lon = std::atan2(-dy, -dx);
				const double lat = std::atan2(dz, std::sqrt(dx * dx + dy * dy));
				double su = (0.5 - lon / (2 * kPi)) * W - 0.5;
				double sv = (0.5 - lat / kPi) * H - 0.5;
				sv = std::min(std::max(sv, 0.0), H - 1.0);
				const double fu = std::floor(su), fv = std::floor(sv);
				int x0 = int(fu) % img.W;
				if (x0 < 0)
					x0 += img.W;
				const int x1 = (x0 + 1) % img.W;
				const int y0i = int(fv), y1i = std::min(y0i + 1, img.H - 1);
				const uint32_t* r0 = img.px + size_t(y0i) * size_t(img.stride);
				const uint32_t* r1 = img.px + size_t(y1i) * size_t(img.stride);
				row[pxi] = lerpPix(r0[x0], r0[x1], r1[x0], r1[x1], float(su - fu), float(sv - fv));
			}
		}
	});
}

void halve(const PanoImage& img, std::vector<uint32_t>& out, int& W2, int& H2)
{
	W2 = img.W / 2;
	H2 = img.H / 2;
	out.assign(size_t(W2) * size_t(H2), 0);
	parallelRows(H2, int(std::max(1u, std::thread::hardware_concurrency())), [&](int y0, int y1) {
		for (int y = y0; y < y1; ++y)
		{
			const uint32_t* a = img.px + size_t(2 * y) * size_t(img.stride);
			const uint32_t* b = a + img.stride;
			uint32_t* o = out.data() + size_t(y) * size_t(W2);
			for (int x = 0; x < W2; ++x)
			{
				const uint32_t p[4] = {a[2 * x], a[2 * x + 1], b[2 * x], b[2 * x + 1]};
				uint32_t res = 0xFF000000u;
				for (int s : {0, 8, 16})
				{
					uint32_t sum = 2;
					for (uint32_t q : p)
						sum += (q >> s) & 255u;
					res |= ((sum / 4) & 255u) << s;
				}
				o[x] = res;
			}
		}
	});
}

// ---------------------------------------------------------------------------------------------

bool GridIndex::build(const CloudRef& cloud, size_t maxPoints, const std::function<bool(double)>& progress)
{
	m_cloud = cloud;
	m_ids.clear();
	m_start.clear();
	m_nx = m_ny = 0;
	if (!cloud.xyz || cloud.n == 0)
		return false;
	if (cloud.n >= size_t(std::numeric_limits<uint32_t>::max()))
		return false;
	m_stride = std::max<size_t>(1, (cloud.n + std::max<size_t>(1, maxPoints) - 1) / std::max<size_t>(1, maxPoints));
	double minX = std::numeric_limits<double>::max(), minY = minX, maxX = -minX, maxY = -minX;
	size_t cnt = 0;
	for (size_t i = 0; i < cloud.n; i += m_stride)
	{
		const float* p = cloud.xyz + 3 * i;
		if (!std::isfinite(p[0]) || !std::isfinite(p[1]) || !std::isfinite(p[2]))
			continue;
		minX = std::min(minX, double(p[0]));
		maxX = std::max(maxX, double(p[0]));
		minY = std::min(minY, double(p[1]));
		maxY = std::max(maxY, double(p[1]));
		++cnt;
	}
	if (cnt == 0)
		return false;
	if (progress && !progress(0.2))
		return false;
	const double area = std::max(1e-6, (maxX - minX) * (maxY - minY));
	m_cell = std::max(2.0 * cloud.scale, std::sqrt(area / 16.0e6));
	m_minX = minX;
	m_minY = minY;
	m_nx = std::max(1, int((maxX - minX) / m_cell) + 1);
	m_ny = std::max(1, int((maxY - minY) / m_cell) + 1);
	const size_t ncell = size_t(m_nx) * size_t(m_ny);
	m_start.assign(ncell + 1, 0);
	auto cellOf = [this](const float* p) {
		const int cx = std::min(m_nx - 1, std::max(0, int((p[0] - m_minX) / m_cell)));
		const int cy = std::min(m_ny - 1, std::max(0, int((p[1] - m_minY) / m_cell)));
		return size_t(cy) * size_t(m_nx) + size_t(cx);
	};
	for (size_t i = 0; i < cloud.n; i += m_stride)
	{
		const float* p = cloud.xyz + 3 * i;
		if (std::isfinite(p[0]) && std::isfinite(p[1]) && std::isfinite(p[2]))
			++m_start[cellOf(p) + 1];
	}
	if (progress && !progress(0.5))
		return false;
	for (size_t c = 0; c < ncell; ++c)
		m_start[c + 1] += m_start[c];
	m_ids.resize(cnt);
	std::vector<uint32_t> fill(m_start.begin(), m_start.end() - 1);
	for (size_t i = 0; i < cloud.n; i += m_stride)
	{
		const float* p = cloud.xyz + 3 * i;
		if (std::isfinite(p[0]) && std::isfinite(p[1]) && std::isfinite(p[2]))
			m_ids[fill[cellOf(p)]++] = uint32_t(i);
	}
	if (progress)
		progress(1.0);
	return true;
}

void GridIndex::forEachNear(double cx, double cy, double r, const std::function<void(uint32_t)>& fn) const
{
	if (m_ids.empty())
		return;
	const double lx = (cx + m_cloud.shift[0]) * m_cloud.scale, ly = (cy + m_cloud.shift[1]) * m_cloud.scale, lr = r * m_cloud.scale;
	const int x0 = std::max(0, int(std::floor((lx - lr - m_minX) / m_cell))), x1 = std::min(m_nx - 1, int(std::floor((lx + lr - m_minX) / m_cell)));
	const int y0 = std::max(0, int(std::floor((ly - lr - m_minY) / m_cell))), y1 = std::min(m_ny - 1, int(std::floor((ly + lr - m_minY) / m_cell)));
	for (int y = y0; y <= y1; ++y)
		for (int x = x0; x <= x1; ++x)
		{
			const size_t c = size_t(y) * size_t(m_nx) + size_t(x);
			for (uint32_t k = m_start[c]; k < m_start[c + 1]; ++k)
				fn(m_ids[k]);
		}
}

// ---------------------------------------------------------------------------------------------

void DepthMap::cellOf(const Vec3& d, int& cx, int& cy) const
{
	const double lon = std::atan2(d[1], d[0]);
	const double lat = std::atan2(d[2], std::hypot(d[0], d[1]));
	cx = int(std::floor((lon + kPi) / (2 * kPi) * m_W));
	cx = ((cx % m_W) + m_W) % m_W;
	cy = std::min(m_H - 1, std::max(0, int(std::floor((kPi / 2 - lat) / kPi * m_H))));
}

void DepthMap::build(const GridIndex& grid, const Vec3& C, double radius, int W)
{
	m_grid = &grid;
	m_C = C;
	m_W = std::max(16, W);
	m_H = m_W / 2;
	m_depth.assign(size_t(m_W) * size_t(m_H), -1.0f);
	m_id.assign(size_t(m_W) * size_t(m_H), None);
	m_list.clear();
	const CloudRef& cloud = grid.cloud();
	const double r2 = radius * radius;
	grid.forEachNear(C[0], C[1], radius, [&](uint32_t i) {
		const Vec3 d = sub(cloud.toGlobal(i), C);
		const double dd = dot(d, d);
		if (dd > r2 || dd < 0.25) // do 0.5 m: nosič / operátor
			return;
		int cx, cy;
		cellOf(d, cx, cy);
		const size_t c = size_t(cy) * size_t(m_W) + size_t(cx);
		const float dist = float(std::sqrt(dd));
		if (m_depth[c] < 0 || dist < m_depth[c])
		{
			m_depth[c] = dist;
			m_id[c] = i;
		}
	});
	for (size_t c = 0; c < m_id.size(); ++c)
		if (m_id[c] != None)
		{
			const Vec3 d = sub(cloud.toGlobal(m_id[c]), C);
			m_list.push_back({m_id[c], {float(d[0]), float(d[1]), float(d[2])}});
		}
}

double DepthMap::depthAt(const Vec3& d, int ring) const
{
	if (m_W == 0)
		return -1;
	int cx, cy;
	cellOf(d, cx, cy);
	const float c0 = m_depth[size_t(cy) * size_t(m_W) + size_t(cx)];
	if (c0 >= 0)
		return c0;
	for (int r = 1; r <= ring; ++r)
	{
		float best = -1;
		for (int oy = -r; oy <= r; ++oy)
			for (int ox = -r; ox <= r; ++ox)
			{
				if (std::max(std::abs(ox), std::abs(oy)) != r)
					continue;
				const int y = cy + oy;
				if (y < 0 || y >= m_H)
					continue;
				const int x = ((cx + ox) % m_W + m_W) % m_W;
				const float v = m_depth[size_t(y) * size_t(m_W) + size_t(x)];
				if (v >= 0 && (best < 0 || v < best))
					best = v;
			}
		if (best >= 0)
			return best;
	}
	return -1;
}

bool DepthMap::occluded(const Vec3& P) const
{
	if (m_W == 0)
		return false;
	auto blocked = [this](const Vec3& Q) {
		const Vec3 d = sub(Q, m_C);
		const double dist = norm(d);
		const double dm = depthAt(d, 1);
		return dm >= 0 && dist > dm + 0.3 + 0.02 * dist;
	};
	// čiary na teréne / podlahe: pri šikmom pohľade stačí pár cm výšky a lúč zasiahne terén pred
	// čiarou; zakrytá je až vtedy, keď je zakrytá aj o 30 cm vyššie (stena, objekt)
	return blocked(P) && blocked({P[0], P[1], P[2] + 0.3});
}

bool DepthMap::pick(const Vec3& d, uint32_t& id, Vec3& P, int ring) const
{
	if (m_W == 0 || !m_grid)
		return false;
	int cx, cy;
	cellOf(d, cx, cy);
	const size_t c0 = size_t(cy) * size_t(m_W) + size_t(cx);
	if (m_id[c0] != None)
	{
		id = m_id[c0];
		P = m_grid->cloud().toGlobal(id);
		return true;
	}
	const double nd = norm(d);
	if (nd <= 0)
		return false;
	for (int r = 1; r <= ring; ++r)
	{
		double bestAng = 1e9;
		uint32_t best = None;
		for (int oy = -r; oy <= r; ++oy)
			for (int ox = -r; ox <= r; ++ox)
			{
				if (std::max(std::abs(ox), std::abs(oy)) != r)
					continue;
				const int y = cy + oy;
				if (y < 0 || y >= m_H)
					continue;
				const int x = ((cx + ox) % m_W + m_W) % m_W;
				const uint32_t i = m_id[size_t(y) * size_t(m_W) + size_t(x)];
				if (i == None)
					continue;
				const Vec3 q = sub(m_grid->cloud().toGlobal(i), m_C);
				const double ang = std::acos(std::min(1.0, std::max(-1.0, dot(q, d) / (norm(q) * nd))));
				if (ang < bestAng)
				{
					bestAng = ang;
					best = i;
				}
			}
		if (best != None)
		{
			id = best;
			P = m_grid->cloud().toGlobal(best);
			return true;
		}
	}
	return false;
}

// ---------------------------------------------------------------------------------------------

void splitByVisibility(const std::vector<std::vector<Vec3>>& lines, const std::vector<char>& closed, const Vec3& C, double radius,
                       const DepthMap* depth, std::vector<VisPiece>& out)
{
	out.clear();
	const bool useDepth = depth && !depth->empty();
	for (size_t li = 0; li < lines.size(); ++li)
	{
		const auto& L = lines[li];
		if (L.size() < 2)
			continue;
		const size_t nseg = (li < closed.size() && closed[li] && L.size() > 2) ? L.size() : L.size() - 1;
		for (size_t k = 0; k < nseg; ++k)
		{
			const Vec3& a = L[k];
			const Vec3& b = L[(k + 1) % L.size()];
			const Vec3 ab = sub(b, a);
			const double len = norm(ab);
			// vzdialenosť stanoviska od úsečky
			const double tt = len > 0 ? std::min(1.0, std::max(0.0, dot(sub(C, a), ab) / (len * len))) : 0.0;
			if (norm(sub(add(a, mul(ab, tt)), C)) > radius)
				continue;
			if (len <= 0)
				continue;
			double t = 0;
			int pieces = 0;
			bool haveRun = false;
			VisPiece run{a, a, false, int(li)};
			while (t < 1.0 && pieces < 4000)
			{
				const Vec3 p = add(a, mul(ab, t));
				const double dist = norm(sub(p, C));
				const double step = std::max(0.03, dist * 0.0044) / len;
				const double t1 = std::min(1.0, t + step);
				const Vec3 q = add(a, mul(ab, t1));
				const Vec3 mid = mul(add(p, q), 0.5);
				const bool inside = norm(sub(mid, C)) <= radius;
				const bool hidden = useDepth && depth->occluded(mid);
				if (inside)
				{
					if (haveRun && run.hidden == hidden && run.b == p)
						run.b = q;
					else
					{
						if (haveRun)
							out.push_back(run);
						run = {p, q, hidden, int(li)};
						haveRun = true;
					}
				}
				t = t1;
				++pieces;
			}
			if (haveRun)
				out.push_back(run);
		}
	}
}

bool clipToView(const View& view, Vec3& a, Vec3& b, double nearZ)
{
	const double za = view.depth(a), zb = view.depth(b);
	if (za < nearZ && zb < nearZ)
		return false;
	if (za < nearZ)
		a = add(a, mul(sub(b, a), (nearZ - za) / (zb - za)));
	else if (zb < nearZ)
		b = add(b, mul(sub(a, b), (nearZ - zb) / (za - zb)));
	return true;
}

// ---------------------------------------------------------------------------------------------

int nearestStation(const std::vector<Station>& st, const Vec3& P)
{
	int best = -1;
	double bd = std::numeric_limits<double>::max();
	for (size_t i = 0; i < st.size(); ++i)
	{
		const Vec3 d = sub(st[i].C, P);
		const double v = d[0] * d[0] + d[1] * d[1] + 9 * d[2] * d[2];
		if (v < bd)
		{
			bd = v;
			best = int(i);
		}
	}
	return best;
}

int stationToward(const std::vector<Station>& st, int cur, double yaw, double maxDist)
{
	if (cur < 0 || cur >= int(st.size()))
		return -1;
	const Vec3& C = st[size_t(cur)].C;
	int best = -1;
	double bs = std::numeric_limits<double>::max();
	for (size_t j = 0; j < st.size(); ++j)
	{
		if (int(j) == cur)
			continue;
		const Vec3 v = sub(st[j].C, C);
		const double h = std::hypot(v[0], v[1]);
		if (h < 0.3 || h > maxDist || std::abs(v[2]) > 2.5)
			continue;
		const double ang = std::abs(wrapPi(std::atan2(v[1], v[0]) - yaw));
		if (ang > 40.0 * kPi / 180.0)
			continue;
		const double s = h * (1 + 2 * ang);
		if (s < bs)
		{
			bs = s;
			best = int(j);
		}
	}
	return best;
}

} // namespace panocore
