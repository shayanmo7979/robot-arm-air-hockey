#include <math.h>
#include <algorithm>

#include "crowd.h"
#include "fssimplewindow.h"

static const unsigned char SKIN[][3] = {
	{255, 224, 189}, {241, 194, 125}, {224, 172, 105}, {198, 134, 66}, {141, 85, 36}, {92, 58, 30}};
static const unsigned char HAIR[][3] = {
	{30, 25, 20}, {90, 56, 30}, {200, 160, 80}, {160, 60, 25}, {170, 170, 175}};
static const unsigned char HUMAN_SHIRT[][3] = {
	{40, 90, 220}, {60, 130, 255}, {30, 60, 170}, {110, 170, 255}};
static const unsigned char ROBOT_SHIRT[][3] = {
	{220, 40, 40}, {255, 85, 70}, {170, 20, 30}, {255, 130, 110}};
static const unsigned char NEUTRAL_SHIRT[][3] = {
	{240, 200, 40}, {60, 170, 90}, {200, 200, 205}, {150, 90, 200}};

static const double HAZE[3] = {20.0, 23.0, 34.0};

// k = 1 is full color; smaller k fades toward the arena haze, so far rows recede
static void SetColor(const unsigned char c[3], double k)
{
	glColor3ub((unsigned char)Clamp(c[0] * k + HAZE[0] * (1.0 - k), 0, 255),
	           (unsigned char)Clamp(c[1] * k + HAZE[1] * (1.0 - k), 0, 255),
	           (unsigned char)Clamp(c[2] * k + HAZE[2] * (1.0 - k), 0, 255));
}

static void CopyColor(unsigned char dst[3], const unsigned char src[3])
{
	for (int i = 0; i < 3; i++)
	{
		dst[i] = src[i];
	}
}

static void ThickLine(Vec2 a, Vec2 b, double w)
{
	Vec2 d = b - a;
	double len = Length(d);
	if (len < 1e-9)
	{
		return;
	}
	Vec2 n = {-d.y / len * w / 2.0, d.x / len * w / 2.0};
	DrawQuad(a.x + n.x, a.y + n.y, b.x + n.x, b.y + n.y, b.x - n.x, b.y - n.y, a.x - n.x, a.y - n.y);
}

double Crowd::Uniform01(void)
{
	rng = rng * 1103515245u + 12345u;
	return (double)((rng >> 8) & 0xFFFF) / 65535.0;
}

void Crowd::Layout(int screenWid, int screenHei, int tableLeft, int tableTop, int tableWid, int tableHei)
{
	int key[6] = {screenWid, screenHei, tableLeft, tableTop, tableWid, tableHei};
	bool same = true;
	for (int i = 0; i < 6; i++)
	{
		if (key[i] != layoutKey[i])
		{
			same = false;
		}
		layoutKey[i] = key[i];
	}
	if (same)
	{
		return;
	}

	fans.clear();
	strips.clear();
	flashes.clear();
	rng = 12345;

	const double boardGap = 40.0;
	BuildStand(0.0, tableLeft - boardGap, 10.0, screenHei - 10.0, true, 0.8);
	BuildStand(tableLeft + tableWid + boardGap, screenWid, 10.0, screenHei - 10.0, false, 0.2);
}

void Crowd::BuildStand(double x1, double x2, double y1, double y2, bool frontOnRight, double humanShare)
{
	double edge = (frontOnRight ? x2 : x1);
	for (int col = 0; ; col++)
	{
		double s = std::max(0.6, 1.0 - 0.06 * col);
		double dim = std::max(0.12, 1.0 - 0.1 * col);
		double colWid = 34.0 * s;
		double left = (frontOnRight ? edge - colWid : edge);
		double right = left + colWid;
		if (left < x1 - 1.0 || right > x2 + 1.0)
		{
			break;
		}
		double cx = (left + right) / 2.0;
		double shade = (col % 2 == 0 ? 1.0 : 0.9);

		strips.push_back({left, y1, right, y2, dim * shade, false});

		for (double y = y1 + 45.0 * s; y <= y2; y += 40.0 * s)
		{
			strips.push_back({left + 1.0, y, right - 1.0, y + 5.0 * s, dim, true});
			if (Uniform01() < 0.07)
			{
				continue;
			}

			Fan fan;
			fan.x = cx + (Uniform01() - 0.5) * 4.0 * s;
			fan.y = y;
			fan.scale = s;
			fan.dim = dim;
			fan.team = (Uniform01() < humanShare ? TEAM_HUMAN : TEAM_ROBOT);
			CopyColor(fan.skin, SKIN[(int)(Uniform01() * 5.999)]);
			CopyColor(fan.hair, HAIR[(int)(Uniform01() * 4.999)]);
			int shirt = (int)(Uniform01() * 3.999);
			if (Uniform01() < 0.12)
			{
				CopyColor(fan.shirt, NEUTRAL_SHIRT[shirt]);
			}
			else if (TEAM_HUMAN == fan.team)
			{
				CopyColor(fan.shirt, HUMAN_SHIRT[shirt]);
			}
			else
			{
				CopyColor(fan.shirt, ROBOT_SHIRT[shirt]);
			}
			fan.hasHair = (Uniform01() < 0.8);
			fan.hasSign = (Uniform01() < 0.06);
			fan.phase = Uniform01() * 2.0 * PI;
			fan.freq = 1.5 + Uniform01() * 1.5;
			fans.push_back(fan);
		}

		edge = (frontOnRight ? left : right);
	}
}

void Crowd::Reset(void)
{
	for (int t = 0; t < 2; t++)
	{
		cheer[t] = 0.0;
		sad[t] = 0.0;
	}
	tension = 0.0;
	holdMood = false;
	flashes.clear();
}

void Crowd::OnGoal(PhysicsEvent ev, bool gameOver)
{
	int winner = (EV_GOAL_HUMAN == ev ? TEAM_HUMAN : TEAM_ROBOT);
	int loser = 1 - winner;
	cheer[winner] = 1.0;
	sad[winner] = 0.0;
	cheer[loser] = 0.0;
	sad[loser] = 1.0;
	holdMood = gameOver;
}

void Crowd::Update(double dt, double puckY, double tableHei)
{
	time += dt;

	if (!holdMood)
	{
		for (int t = 0; t < 2; t++)
		{
			cheer[t] = std::max(0.0, cheer[t] - 0.45 * dt);
			sad[t] = std::max(0.0, sad[t] - 0.45 * dt);
		}
	}

	double nearGoal = std::min(puckY, tableHei - puckY);
	double target = Clamp(1.0 - nearGoal / 180.0, 0.0, 1.0);
	tension += (target - tension) * std::min(1.0, 4.0 * dt);

	std::vector<Flash> alive;
	for (Flash f : flashes)
	{
		f.life -= dt;
		if (f.life > 0.0)
		{
			alive.push_back(f);
		}
	}
	flashes = alive;

	if (fans.empty())
	{
		return;
	}
	for (int t = 0; t < 2; t++)
	{
		if (Uniform01() < 30.0 * cheer[t] * dt)
		{
			for (int tries = 0; tries < 10; tries++)
			{
				const Fan &fan = fans[(size_t)(Uniform01() * (fans.size() - 1))];
				if (fan.team == t)
				{
					flashes.push_back({fan.x, fan.y - 30.0 * fan.scale, 0.3});
					break;
				}
			}
		}
	}
}

void Crowd::Draw(void) const
{
	const unsigned char standCol[3] = {58, 62, 80};
	const unsigned char benchCol[3] = {35, 38, 50};
	for (const Strip &st : strips)
	{
		SetColor(st.bench ? benchCol : standCol, st.dim);
		DrawRect(st.x1, st.y1, st.x2, st.y2, true);
	}

	for (const Fan &fan : fans)
	{
		DrawFan(fan);
	}

	glEnable(GL_BLEND);
	glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
	for (const Flash &f : flashes)
	{
		double a = f.life / 0.3;
		glColor4ub(255, 255, 230, (unsigned char)(110 * a));
		DrawCircle(f.x, f.y, 4.0 + 8.0 * a);
		glColor4ub(255, 255, 255, (unsigned char)(255 * a));
		DrawCircle(f.x, f.y, 3.0);
		ThickLine({f.x - 14.0 * a, f.y}, {f.x + 14.0 * a, f.y}, 1.5);
		ThickLine({f.x, f.y - 14.0 * a}, {f.x, f.y + 14.0 * a}, 1.5);
	}
	glDisable(GL_BLEND);
}

void Crowd::DrawFan(const Fan &fan) const
{
	double s = fan.scale;
	double c = cheer[fan.team];
	double sd = sad[fan.team];

	double bob = sin(time * fan.freq + fan.phase) * (1.2 + 2.5 * tension) * s;
	double jump = c * fabs(sin(time * 9.0 + fan.phase)) * 11.0 * s;
	double x = fan.x + sin(time * 7.0 + fan.phase) * c * 2.0 * s;
	double yb = fan.y - bob - jump + sd * 4.0 * s;
	double k = fan.dim * (1.0 - 0.25 * sd);

	SetColor(fan.shirt, k);
	DrawRoundedRect(x - 11.0 * s, yb - 21.0 * s, x + 11.0 * s, yb, true, 5.0 * s);

	double up = Clamp(c * 1.4, 0.0, 1.0);
	for (double side : {-1.0, 1.0})
	{
		Vec2 shoulder = {x + side * 9.0 * s, yb - 17.0 * s};
		Vec2 down = {x + side * 13.0 * s, yb - 2.0 * s};
		Vec2 raised = {x + side * (17.0 + 3.0 * sin(time * 12.0 + fan.phase + side)) * s, yb - 42.0 * s};
		if (fan.hasSign)
		{
			raised = {x + side * 12.0 * s, yb - 44.0 * s};
			up = std::max(up, 0.85);
		}
		Vec2 hand = down + (raised - down) * up;
		SetColor(fan.shirt, k * 0.85);
		ThickLine(shoulder, hand, 5.0 * s);
		SetColor(fan.skin, k);
		DrawCircle(hand.x, hand.y, 2.6 * s);
	}

	double hy = yb - 29.0 * s + sd * 3.0 * s;
	if (fan.hasHair)
	{
		SetColor(fan.hair, k);
		DrawCircle(x, hy - 2.5 * s, 8.3 * s);
	}
	SetColor(fan.skin, k);
	DrawCircle(x, hy, 8.0 * s);
	if (s > 0.7)
	{
		glColor3ub(20, 20, 25);
		DrawCircle(x - 3.0 * s, hy - 1.0 * s, 1.1 * s);
		DrawCircle(x + 3.0 * s, hy - 1.0 * s, 1.1 * s);
	}

	if (fan.hasSign)
	{
		double sx = x + sin(time * 10.0 + fan.phase) * c * 3.0 * s;
		double sy = yb - 52.0 * s;
		const unsigned char white[3] = {245, 245, 245};
		SetColor(white, k);
		DrawRect(sx - 15.0 * s, sy - 9.0 * s, sx + 15.0 * s, sy + 9.0 * s, true);
		SetColor(TEAM_HUMAN == fan.team ? HUMAN_SHIRT[0] : ROBOT_SHIRT[0], k);
		DrawRect(sx - 15.0 * s, sy - 3.0 * s, sx + 15.0 * s, sy + 3.0 * s, true);
	}
}
