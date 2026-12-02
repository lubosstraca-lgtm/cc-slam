#include "PanoCore.h"
#include "SymEigen3.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <limits>
#include <sstream>
#include <thread>
#include <unordered_map>
#include <iomanip>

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

void renderView(const PanoImage& img, const Station& st, const View& view, uint32_t* out, int outStride, int threads, Sample sample,
                double maskLat)
{
	if (!img.px || img.W <= 1 || img.H <= 1 || view.w <= 0 || view.h <= 0)
		return;
	const Vec3 f = view.forward(), r = view.right(), u = view.up();
	// smerové vektory v súradniciach kamery: ray = f + x r + y u  ->  R^T ray = F + x Rr + y Ru
	const Vec3 F = toCamera(st.R, f), Rr = toCamera(st.R, r), Ru = toCamera(st.R, u);
	const double t = std::tan(view.fov / 2), hh = view.h / 2.0;
	const double W = img.W, H = img.H;
	const bool masking = maskLat > -kPi / 2;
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
				if (masking && lat < maskLat)
				{
					row[pxi] = 0;
					continue;
				}
				double su = (0.5 - lon / (2 * kPi)) * W - 0.5;
				double sv = (0.5 - lat / kPi) * H - 0.5;
				sv = std::min(std::max(sv, 0.0), H - 1.0);
				const double fu = std::floor(su), fv = std::floor(sv);
				int x0 = int(fu) % img.W;
				if (x0 < 0)
					x0 += img.W;
				if (sample == Sample::Nearest)
				{
					const int xn = (su - fu >= 0.5) ? (x0 + 1) % img.W : x0;
					const int yn = std::min(img.H - 1, int(fv) + (sv - fv >= 0.5 ? 1 : 0));
					row[pxi] = img.px[size_t(yn) * size_t(img.stride) + size_t(xn)];
					continue;
				}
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

void DepthMap::build(const LocalCloud& lc, int W)
{
	m_lc = &lc;
	m_C = lc.center();
	m_W = std::max(16, W);
	m_H = m_W / 2;
	m_depth.assign(size_t(m_W) * size_t(m_H), -1.0f);
	m_id.assign(size_t(m_W) * size_t(m_H), None);
	for (size_t i = 0; i < lc.size(); ++i)
	{
		const Vec3 d = lc.rel(i);
		int cx, cy;
		cellOf(d, cx, cy);
		const size_t c = size_t(cy) * size_t(m_W) + size_t(cx);
		const float dist = float(norm(d));
		if (m_depth[c] < 0 || dist < m_depth[c])
		{
			m_depth[c] = dist;
			m_id[c] = uint32_t(i);
		}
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
	if (m_W == 0 || !m_lc)
		return false;
	int cx, cy;
	cellOf(d, cx, cy);
	const size_t c0 = size_t(cy) * size_t(m_W) + size_t(cx);
	if (m_id[c0] != None)
	{
		id = m_lc->id(m_id[c0]);
		P = m_lc->global(m_id[c0]);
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
				const Vec3 q = m_lc->rel(i);
				const double ang = std::acos(std::min(1.0, std::max(-1.0, dot(q, d) / (norm(q) * nd))));
				if (ang < bestAng)
				{
					bestAng = ang;
					best = i;
				}
			}
		if (best != None)
		{
			id = m_lc->id(best);
			P = m_lc->global(best);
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

// ---------------------------------------------------------------------------------------------
// Lokálne mračno stanoviska

void LocalCloud::build(const GridIndex& grid, const Vec3& C, double radius, size_t maxPoints)
{
	m_grid = &grid;
	m_C = C;
	m_id.clear();
	m_p.clear();
	m_keys.clear();
	m_start.clear();
	m_order.clear();
	m_thinned = false;
	const CloudRef& cloud = grid.cloud();
	const double r2 = radius * radius;
	grid.forEachNear(C[0], C[1], radius, [&](uint32_t i) {
		const Vec3 d = sub(cloud.toGlobal(i), C);
		const double dd = dot(d, d);
		if (dd > r2 || dd < 0.25) // do 0.5 m: nosič / operátor
			return;
		m_id.push_back(i);
	});
	size_t step = 1;
	if (maxPoints > 0 && m_id.size() > maxPoints)
	{
		step = (m_id.size() + maxPoints - 1) / maxPoints;
		m_thinned = true;
		size_t k = 0;
		for (size_t i = 0; i < m_id.size(); i += step)
			m_id[k++] = m_id[i];
		m_id.resize(k);
	}
	m_p.resize(3 * m_id.size());
	for (size_t i = 0; i < m_id.size(); ++i)
	{
		const Vec3 d = sub(cloud.toGlobal(m_id[i]), C);
		m_p[3 * i] = float(d[0]);
		m_p[3 * i + 1] = float(d[1]);
		m_p[3 * i + 2] = float(d[2]);
	}
}

namespace
{
inline uint64_t voxKey(int x, int y, int z)
{
	return (uint64_t(uint32_t(x + 1048576) & 0x1FFFFF) << 42) | (uint64_t(uint32_t(y + 1048576) & 0x1FFFFF) << 21) |
	       uint64_t(uint32_t(z + 1048576) & 0x1FFFFF);
}
} // namespace

void LocalCloud::buildVoxels(double voxel)
{
	m_vox = voxel;
	const size_t n = m_id.size();
	std::vector<std::pair<uint64_t, uint32_t>> kv(n);
	for (size_t i = 0; i < n; ++i)
		kv[i] = {voxKey(int(std::floor(m_p[3 * i] / voxel)), int(std::floor(m_p[3 * i + 1] / voxel)), int(std::floor(m_p[3 * i + 2] / voxel))),
		         uint32_t(i)};
	std::sort(kv.begin(), kv.end());
	m_keys.clear();
	m_start.clear();
	m_order.resize(n);
	for (size_t i = 0; i < n; ++i)
	{
		if (i == 0 || kv[i].first != kv[i - 1].first)
		{
			m_keys.push_back(kv[i].first);
			m_start.push_back(uint32_t(i));
		}
		m_order[i] = kv[i].second;
	}
	m_start.push_back(uint32_t(n));
}

double LocalCloud::nearest(const Vec3& P, double maxR) const
{
	if (m_keys.empty() || m_vox <= 0)
		return -1;
	const Vec3 d = sub(P, m_C);
	const int cx = int(std::floor(d[0] / m_vox)), cy = int(std::floor(d[1] / m_vox)), cz = int(std::floor(d[2] / m_vox));
	const int r = int(std::ceil(maxR / m_vox));
	double best = maxR * maxR;
	bool found = false;
	for (int z = cz - r; z <= cz + r; ++z)
		for (int y = cy - r; y <= cy + r; ++y)
			for (int x = cx - r; x <= cx + r; ++x)
			{
				const uint64_t k = voxKey(x, y, z);
				const auto it = std::lower_bound(m_keys.begin(), m_keys.end(), k);
				if (it == m_keys.end() || *it != k)
					continue;
				const size_t v = size_t(it - m_keys.begin());
				for (uint32_t j = m_start[v]; j < m_start[v + 1]; ++j)
				{
					const float* p = &m_p[3 * m_order[j]];
					const double ex = p[0] - d[0], ey = p[1] - d[1], ez = p[2] - d[2];
					const double dd = ex * ex + ey * ey + ez * ez;
					if (dd <= best)
					{
						best = dd;
						found = true;
					}
				}
			}
	return found ? std::sqrt(best) : -1.0;
}

// ---------------------------------------------------------------------------------------------
// Obraz mračna

void CloudImage::build(const LocalCloud& lc, const Station& st, int Wd, const std::vector<uint32_t>& colors, double sizeFactor)
{
	W = std::max(16, Wd);
	H = W / 2;
	argb.assign(size_t(W) * size_t(H), 0u);
	depth.assign(size_t(W) * size_t(H), -1.0f);
	const double cellRad = 2 * kPi / W;
	for (size_t i = 0; i < lc.size() && i < colors.size(); ++i)
	{
		if (colors[i] & 0xFF000000u)
			continue;
		const Vec3 d = lc.rel(i);
		const double dist = norm(d);
		const Vec3 dc = toCamera(st.R, d);
		double u, v;
		dirToPano(dc, W, H, u, v);
		const int cu = int(u), cv = std::min(H - 1, std::max(0, int(v)));
		int r = int(std::lround(0.02 * sizeFactor / (dist * cellRad) / 2));
		r = std::min(8, std::max(0, r));
		const double lat = (0.5 - (cv + 0.5) / H) * kPi;
		const int ru = std::min(24, int(std::lround(r / std::max(0.15, std::cos(lat)))));
		const float df = float(dist);
		const uint32_t col = 0xFF000000u | colors[i];
		for (int y = std::max(0, cv - r); y <= std::min(H - 1, cv + r); ++y)
		{
			float* drow = &depth[size_t(y) * size_t(W)];
			uint32_t* crow = &argb[size_t(y) * size_t(W)];
			for (int x = cu - ru; x <= cu + ru; ++x)
			{
				const int xx = ((x % W) + W) % W;
				if (drow[xx] < 0 || df < drow[xx])
				{
					drow[xx] = df;
					crow[xx] = col;
				}
			}
		}
	}
}

double CloudImage::depthAt(const Station& st, const Vec3& d) const
{
	if (W == 0)
		return -1;
	double u, v;
	dirToPano(toCamera(st.R, d), W, H, u, v);
	const int x = ((int(u) % W) + W) % W, y = std::min(H - 1, std::max(0, int(v)));
	return depth[size_t(y) * size_t(W) + size_t(x)];
}

// ---------------------------------------------------------------------------------------------

void deviationPieces(const std::vector<VisPiece>& in, const LocalCloud& lc, double step, double maxR, std::vector<VisPiece>& out)
{
	out.clear();
	for (const VisPiece& p : in)
	{
		const Vec3 ab = sub(p.b, p.a);
		const double len = norm(ab);
		const int n = std::max(1, std::min(2000, int(std::ceil(len / step))));
		for (int k = 0; k < n; ++k)
		{
			VisPiece q = p;
			q.a = add(p.a, mul(ab, double(k) / n));
			q.b = add(p.a, mul(ab, double(k + 1) / n));
			q.dev = float(lc.nearest(mul(add(q.a, q.b), 0.5), maxR));
			out.push_back(q);
		}
	}
}

// ---------------------------------------------------------------------------------------------

uint32_t classColor(int cls)
{
	switch (cls)
	{
	case 0:
	case 1:
		return 0xB4B4B4;
	case 2:
		return 0xA0703C; // terén
	case 3:
		return 0x9AD86A;
	case 4:
		return 0x46B43C;
	case 5:
		return 0x1E7828; // vysoká vegetácia
	case 6:
		return 0xE6502D; // budova
	case 7:
	case 18:
		return 0xFF00FF; // šum
	case 8:
		return 0xFFFF00;
	case 9:
		return 0x2878FF; // voda
	case 10:
		return 0x8C5A28;
	case 11:
		return 0x505050; // cesta
	case 13:
	case 14:
		return 0xFFC800; // vodiče
	case 15:
		return 0xC8C800;
	case 17:
		return 0x00C8C8; // most
	default:
	{
		const uint32_t h = uint32_t(cls) * 2654435761u;
		return 0x404040u | (h & 0xBFBFBFu);
	}
	}
}

uint32_t rampColor(double t)
{
	t = std::min(1.0, std::max(0.0, t));
	// modrá -> azúrová -> zelená -> žltá -> červená
	const double stops[5][3] = {{0, 0, 255}, {0, 255, 255}, {0, 255, 0}, {255, 255, 0}, {255, 0, 0}};
	const double f = t * 4;
	const int i = std::min(3, int(f));
	const double w = f - i;
	uint32_t c = 0;
	for (int k = 0; k < 3; ++k)
		c |= uint32_t(std::lround(stops[i][k] + (stops[i + 1][k] - stops[i][k]) * w)) << (16 - 8 * k);
	return c;
}

// ---------------------------------------------------------------------------------------------

std::vector<Quad> detectPlates(const std::vector<Vec3>& bright, const std::function<double(double, double)>& groundZ, double grow)
{
	std::vector<Quad> out;
	const size_t n = bright.size();
	if (n == 0)
		return out;
	// zhluky: voxely 6 cm, susedné voxely spojené
	const double vox = 0.06;
	std::unordered_map<uint64_t, std::vector<uint32_t>> cells;
	cells.reserve(n);
	std::vector<std::array<int, 3>> key(n);
	for (size_t i = 0; i < n; ++i)
	{
		key[i] = {int(std::floor(bright[i][0] / vox)), int(std::floor(bright[i][1] / vox)), int(std::floor(bright[i][2] / vox))};
		cells[voxKey(key[i][0], key[i][1], key[i][2])].push_back(uint32_t(i));
	}
	std::vector<int> label(n, -1);
	int nl = 0;
	std::vector<uint32_t> stack;
	for (size_t s0 = 0; s0 < n; ++s0)
	{
		if (label[s0] >= 0)
			continue;
		std::vector<uint32_t> members;
		stack.assign(1, uint32_t(s0));
		label[s0] = nl;
		while (!stack.empty())
		{
			const uint32_t i = stack.back();
			stack.pop_back();
			members.push_back(i);
			for (int dz = -1; dz <= 1; ++dz)
				for (int dy = -1; dy <= 1; ++dy)
					for (int dx = -1; dx <= 1; ++dx)
					{
						const auto it = cells.find(voxKey(key[i][0] + dx, key[i][1] + dy, key[i][2] + dz));
						if (it == cells.end())
							continue;
						for (uint32_t j : it->second)
							if (label[j] < 0)
							{
								label[j] = nl;
								stack.push_back(j);
							}
					}
		}
		++nl;
		if (members.size() < 8 || members.size() > 20000)
			continue;
		// PCA
		Vec3 c{0, 0, 0};
		for (uint32_t i : members)
			c = add(c, bright[i]);
		c = mul(c, 1.0 / members.size());
		double A[3][3] = {{0, 0, 0}, {0, 0, 0}, {0, 0, 0}};
		for (uint32_t i : members)
		{
			const Vec3 d = sub(bright[i], c);
			for (int a = 0; a < 3; ++a)
				for (int b = 0; b < 3; ++b)
					A[a][b] += d[size_t(a)] * d[size_t(b)];
		}
		double w[3], V[3][3];
		slamnrm::eigenSym3(A, w, V);
		// stĺpce V: vlastné vektory (vzostupne): 0 = normála, 2 = dĺžka
		const Vec3 e3{V[0][0], V[1][0], V[2][0]}, e2{V[0][1], V[1][1], V[2][1]}, e1{V[0][2], V[1][2], V[2][2]};
		double mn[3] = {1e9, 1e9, 1e9}, mx[3] = {-1e9, -1e9, -1e9};
		for (uint32_t i : members)
		{
			const Vec3 d = sub(bright[i], c);
			const double pr[3] = {dot(d, e1), dot(d, e2), dot(d, e3)};
			for (int k = 0; k < 3; ++k)
			{
				mn[k] = std::min(mn[k], pr[k]);
				mx[k] = std::max(mx[k], pr[k]);
			}
		}
		const double L1 = mx[0] - mn[0], L2 = mx[1] - mn[1], L3 = mx[2] - mn[2];
		if (L1 < 0.28 || L1 > 0.78 || L2 < 0.07 || L2 > 0.32 || L3 > 0.07)
			continue;
		if (std::abs(e3[2]) > 0.4 || std::abs(e1[2]) > 0.35)
			continue; // zvislá tabuľa, dlhšia strana vodorovne
		const double gz = groundZ ? groundZ(c[0], c[1]) : std::nan("");
		if (std::isfinite(gz) && (c[2] - gz < 0.15 || c[2] - gz > 1.6))
			continue;
		const Vec3 m = add(c, add(mul(e1, (mn[0] + mx[0]) / 2), mul(e2, (mn[1] + mx[1]) / 2)));
		const double h1 = L1 / 2 * grow, h2 = L2 / 2 * grow + 0.03;
		Quad q;
		q.c[0] = add(m, add(mul(e1, -h1), mul(e2, -h2)));
		q.c[1] = add(m, add(mul(e1, h1), mul(e2, -h2)));
		q.c[2] = add(m, add(mul(e1, h1), mul(e2, h2)));
		q.c[3] = add(m, add(mul(e1, -h1), mul(e2, h2)));
		out.push_back(q);
	}
	return out;
}

void pixelatePolygon(uint32_t* img, int w, int h, int stride, const std::vector<std::array<double, 2>>& poly, int block)
{
	if (poly.size() < 3 || w <= 0 || h <= 0)
		return;
	double x0 = 1e18, y0 = 1e18, x1 = -1e18, y1 = -1e18;
	for (const auto& p : poly)
	{
		x0 = std::min(x0, p[0]);
		x1 = std::max(x1, p[0]);
		y0 = std::min(y0, p[1]);
		y1 = std::max(y1, p[1]);
	}
	const int ix0 = std::max(0, int(std::floor(x0))), ix1 = std::min(w - 1, int(std::ceil(x1)));
	const int iy0 = std::max(0, int(std::floor(y0))), iy1 = std::min(h - 1, int(std::ceil(y1)));
	if (ix0 > ix1 || iy0 > iy1)
		return;
	auto inside = [&poly](double x, double y) {
		bool in = false;
		for (size_t i = 0, j = poly.size() - 1; i < poly.size(); j = i++)
			if ((poly[i][1] > y) != (poly[j][1] > y) &&
			    x < (poly[j][0] - poly[i][0]) * (y - poly[i][1]) / (poly[j][1] - poly[i][1]) + poly[i][0])
				in = !in;
		return in;
	};
	block = std::max(2, block);
	for (int by = iy0; by <= iy1; by += block)
		for (int bx = ix0; bx <= ix1; bx += block)
		{
			uint64_t sr = 0, sg = 0, sb = 0, cnt = 0;
			const int ey = std::min(iy1, by + block - 1), ex = std::min(ix1, bx + block - 1);
			for (int y = by; y <= ey; ++y)
				for (int x = bx; x <= ex; ++x)
				{
					const uint32_t p = img[size_t(y) * size_t(stride) + size_t(x)];
					sr += (p >> 16) & 255;
					sg += (p >> 8) & 255;
					sb += p & 255;
					++cnt;
				}
			if (!cnt)
				continue;
			const uint32_t avg = 0xFF000000u | (uint32_t(sr / cnt) << 16) | (uint32_t(sg / cnt) << 8) | uint32_t(sb / cnt);
			for (int y = by; y <= ey; ++y)
				for (int x = bx; x <= ex; ++x)
					if (inside(x + 0.5, y + 0.5) || inside(bx + block / 2.0, by + block / 2.0))
						img[size_t(y) * size_t(stride) + size_t(x)] = avg;
		}
}

// ---------------------------------------------------------------------------------------------

std::vector<NamedPoint> parseNamedPoints(const std::string& text)
{
	std::vector<NamedPoint> out;
	std::istringstream in(text);
	std::string line;
	while (std::getline(in, line))
	{
		const size_t hash = line.find('#');
		if (hash != std::string::npos)
			line = line.substr(0, hash);
		for (char& c : line)
			if (c == ';' || c == '\t' || c == ',')
				c = ' ';
		std::istringstream ls(line);
		std::vector<std::string> f;
		std::string tok;
		while (ls >> tok)
			f.push_back(tok);
		// názov + 3 čísla, alebo 3 čísla (názov = poradie)
		std::vector<double> num;
		std::string name;
		for (const std::string& t : f)
		{
			double v;
			if (toDouble(t, v) && (num.size() < 3))
				num.push_back(v);
			else if (name.empty() && num.empty())
				name = t;
		}
		if (num.size() < 3)
			continue;
		NamedPoint p;
		p.name = name.empty() ? std::to_string(out.size() + 1) : name;
		p.a = num[0];
		p.b = num[1];
		p.z = num[2];
		out.push_back(p);
	}
	return out;
}

void mapToStations(std::vector<NamedPoint>& pts, const std::vector<Station>& st, std::string& how)
{
	how = "x = 1. stĺpec, y = 2. stĺpec";
	if (pts.empty() || st.empty())
		return;
	double cx = 0, cy = 0;
	for (const Station& s : st)
	{
		cx += s.C[0];
		cy += s.C[1];
	}
	cx /= st.size();
	cy /= st.size();
	int best = 0;
	double bd = 1e300;
	for (int k = 0; k < 4; ++k)
	{
		const bool swap = k & 1, neg = k & 2;
		double ax = 0, ay = 0;
		for (const NamedPoint& p : pts)
		{
			double x = swap ? p.b : p.a, y = swap ? p.a : p.b;
			if (neg)
				x = -x, y = -y;
			ax += x;
			ay += y;
		}
		ax /= pts.size();
		ay /= pts.size();
		const double d = std::hypot(ax - cx, ay - cy);
		if (d < bd)
		{
			bd = d;
			best = k;
		}
	}
	const bool swap = best & 1, neg = best & 2;
	for (NamedPoint& p : pts)
	{
		double x = swap ? p.b : p.a, y = swap ? p.a : p.b;
		if (neg)
			x = -x, y = -y;
		p.a = x;
		p.b = y;
	}
	how = std::string(swap ? "stĺpce vymenené" : "poradie stĺpcov ako v súbore") + (neg ? ", znamienka otočené (S-JTSK kladné -> záporné)" : "");
}

// ---------------------------------------------------------------------------------------------

namespace
{
std::string num(double v)
{
	std::ostringstream o;
	o << std::fixed << std::setprecision(4) << v;
	return o.str();
}
} // namespace

void DxfWriter::layer(const std::string& name, int color)
{
	for (const auto& l : m_layers)
		if (l.first == name)
			return;
	m_layers.push_back({name, color});
}

void DxfWriter::point(const std::string& layer, const Vec3& p)
{
	m_ent += "0\nPOINT\n8\n" + layer + "\n10\n" + num(p[0]) + "\n20\n" + num(p[1]) + "\n30\n" + num(p[2]) + "\n";
}

void DxfWriter::text(const std::string& layer, const Vec3& p, double height, const std::string& t)
{
	m_ent += "0\nTEXT\n8\n" + layer + "\n10\n" + num(p[0]) + "\n20\n" + num(p[1]) + "\n30\n" + num(p[2]) + "\n40\n" + num(height) + "\n1\n" + t + "\n";
}

void DxfWriter::circle(const std::string& layer, const Vec3& c, double r)
{
	m_ent += "0\nCIRCLE\n8\n" + layer + "\n10\n" + num(c[0]) + "\n20\n" + num(c[1]) + "\n30\n" + num(c[2]) + "\n40\n" + num(r) + "\n";
}

void DxfWriter::polyline(const std::string& layer, const std::vector<Vec3>& pts, bool closed, int color)
{
	if (pts.size() < 2)
		return;
	m_ent += "0\nPOLYLINE\n8\n" + layer + "\n";
	if (color != 256)
		m_ent += "62\n" + std::to_string(color) + "\n";
	m_ent += "66\n1\n10\n0.0\n20\n0.0\n30\n0.0\n70\n" + std::to_string(8 | (closed ? 1 : 0)) + "\n";
	for (const Vec3& p : pts)
		m_ent += "0\nVERTEX\n8\n" + layer + "\n10\n" + num(p[0]) + "\n20\n" + num(p[1]) + "\n30\n" + num(p[2]) + "\n70\n32\n";
	m_ent += "0\nSEQEND\n8\n" + layer + "\n";
}

std::string DxfWriter::str() const
{
	std::string s = "0\nSECTION\n2\nTABLES\n0\nTABLE\n2\nLAYER\n70\n" + std::to_string(m_layers.size()) + "\n";
	for (const auto& l : m_layers)
		s += "0\nLAYER\n2\n" + l.first + "\n70\n0\n62\n" + std::to_string(l.second) + "\n6\nCONTINUOUS\n";
	s += "0\nENDTAB\n0\nENDSEC\n0\nSECTION\n2\nENTITIES\n" + m_ent + "0\nENDSEC\n0\nEOF\n";
	return s;
}

} // namespace panocore
