#include <stdlib.h>
#include <stdio.h>
#include <iostream>
#include <math.h>
#include <time.h>
#include <chrono>

#include "table_puck.h"
#include "fssimplewindow.h"
#include "ysglfontdata.h"
#include "yssimplesound.h"


void Puck::Reset(Vec2 startPos, const TableConfig& cfg) {
	// Reset (Set position to table center)
	s.pos = startPos;
	s.vel = { 0, 0 };
	s.radius = cfg.puckRadius;
}

bool Puck::EdgeBounce(Vec2 edge, const TableConfig& cfg) {
	Vec2 d = s.pos - edge;
	double dist = Length(d);

	if (dist > s.radius || dist == 0) return false;

	else {
		Vec2 n = d / dist;
		s.pos = edge + n * s.radius;
		double vn = Dot(s.vel, n);

		if (vn < 0) {
			s.vel = s.vel - n * ((1 + cfg.wallRestitution) * vn);
			return true;
		}
	}

	return false;
}

PhysicsEvent Puck::WallBounce(const TableConfig& cfg, bool goalsOpen) {

	double cent = cfg.width / 2;
	double goalLeft = cent - cfg.goalWidth / 2;
	double goalRight = cent + cfg.goalWidth / 2;
	double puckLeft = s.pos.x - s.radius;
	double puckRight = s.pos.x + s.radius;
	double puckTop = s.pos.y - s.radius;
	double puckBot = s.pos.y + s.radius;

	PhysicsEvent event = EV_NONE;

	// Goal check
	if (puckBot <= 0) return EV_GOAL_HUMAN;
	if (puckTop >= cfg.height) return EV_GOAL_ROBOT;

	// Goalpost collisions
	if (EdgeBounce({ goalLeft, 0 }, cfg) || EdgeBounce({ goalRight, 0 }, cfg) ||
		EdgeBounce({ goalLeft, cfg.height }, cfg) || EdgeBounce({ goalRight, cfg.height }, cfg))
	{
		event = EV_POST_HIT;
	}

	// Left check
	double leftDist = s.pos.x;
	bool leftApproach = s.vel.x < 0;
	if (leftDist <= s.radius && leftApproach) {
		s.pos.x = s.radius;
		s.vel.x = -s.vel.x * cfg.wallRestitution;
		event = EV_WALL_HIT;
	}

	// Right check
	double rightDist = cfg.width - s.pos.x;
	bool rightApproach = s.vel.x > 0;
	if (rightDist <= s.radius && rightApproach) {
		s.pos.x = cfg.width - s.radius;
		s.vel.x = -s.vel.x * cfg.wallRestitution;
		event = EV_WALL_HIT;
	}

	// Top check
	double topDist = s.pos.y;
	bool topApproach = s.vel.y < 0;
	if (topDist <= s.radius && topApproach) {

		if (s.pos.x <= goalLeft || s.pos.x >= goalRight) {
			s.pos.y = s.radius;
			s.vel.y = -s.vel.y * cfg.wallRestitution;
			event = EV_WALL_HIT;
		}
	}

	// Bottom check
	double botDist = cfg.height - s.pos.y;
	bool botApproach = s.vel.y > 0;
	if (botDist <= s.radius && botApproach) {

		if (s.pos.x <= goalLeft || s.pos.x >= goalRight) {
			s.pos.y = cfg.height - s.radius;
			s.vel.y = -s.vel.y * cfg.wallRestitution;
			event = EV_WALL_HIT;
		}
	}

	return event;
}

PhysicsEvent Puck::Update(double dt, const TableConfig& cfg, bool goalsOpen) {
	// 1. Friction slows the puck
	s.vel = s.vel * exp(-cfg.friction * dt);

	// 2. Cap the speed, stop at threshold
	if (Length(s.vel) > cfg.maxPuckSpeed) {
		s.vel = Normalize(s.vel) * cfg.maxPuckSpeed;
	}

	if (Length(s.vel) < cfg.restThreshold) s.vel = { 0, 0 };

	// 3. Move
	s.pos = s.pos + s.vel * dt;

	// 4. Check walls and goals return what happened
	return WallBounce(cfg);
}

bool Puck::CollideWithMallet(const MalletState& m, const TableConfig& cfg) {
	Vec2 d = s.pos - m.pos;
	double dist = Length(d);
	double minDist = s.radius + m.radius;

	// No collision
	if (dist >= minDist) return false;

	Vec2 n = (dist == 0) ? Vec2{ 0, 1 } : d * (1.0 / dist);   // from mallet to puck
	s.pos = m.pos + n * minDist;                             // push out of overlap
	double vn = Dot(s.vel - m.vel, n);                       // closing speed along the normal
	if (vn < 0) s.vel = s.vel - n * ((1 + cfg.malletRestitution) * vn);
	return true;
}

Vec2 Puck::PredictPosition(double t, const TableConfig& cfg) const {
	Puck sim = *this;
	double substep = 1.0 / 200;
	for (double el = 0.0; el < t; el += substep) {
		sim.Update(substep, cfg, false);
	}

	return sim.s.pos;
}

PredictResult Puck::PredictLineCrossing(double lineY, double maxTime, const TableConfig& cfg) const {
	Puck sim = *this;
	double substep = 1.0 / 200;
	double time = 0.0;

	PredictResult p;
	p.found = false;
	p.point = { 0.0, 0.0 };
	p.time = 0.0;

	double prevY = 0.0;
	double curY = 0.0;
	Vec2 prev = { 0.0, 0.0 };

	for (double el = 0.0; el < maxTime; el += substep) {

		prevY = sim.s.pos.y;
		prev = sim.s.pos;

		sim.Update(substep, cfg, false);
		curY = sim.s.pos.y;

		// lineY was crossed in either direction by the puck
		if ((prevY - lineY) * (curY - lineY) <= 0 && prevY != curY) {
			p.found = true;
			double f = (lineY - prevY) / (curY - prevY);
			p.point = prev + (sim.s.pos - prev) * f;
			p.time = el + substep * f;
			break;
		}
	}

	return p;
}

void Puck::Draw() const {
	glColor3ub(0, 0, 0);
	DrawCircle(TABLE_OX + s.pos.x, TABLE_OY + s.pos.y, s.radius);
}

Table::Table() {
	ox = TABLE_OX;
	oy = TABLE_OY;
}

const TableConfig& Table::GetConfig() const { return cfg; }

double Table::GoalLeft() const { return cfg.width / 2 - cfg.goalWidth / 2 + ox; }

double Table::GoalRight() const { return cfg.width / 2 + cfg.goalWidth / 2 + oy; }


// Filled half circle centered on (cx, cy). dir = +1 opens downward on screen, -1 opens upward.
static void DrawHalfDisc(double cx, double cy, double r, int dir) {
	glBegin(GL_TRIANGLE_FAN);
	glVertex2d(cx, cy);
	for (int i = 0; i <= 32; i++) {
		double a = PI * i / 32.0;
		glVertex2d(cx + r * cos(a), cy + dir * r * sin(a));
	}
	glEnd();
}


// Red ring with a light center and a small red dot, used for the face-off circles
static void DrawFaceoff(double x, double y) {
	glColor3ub(225, 120, 120);
	DrawCircle(x, y, 26);
	glColor3ub(242, 246, 252);
	DrawCircle(x, y, 21);
	glColor3ub(225, 120, 120);
	DrawCircle(x, y, 6);
}

void Table::Draw() const {
	double x1 = TABLE_OX, y1 = TABLE_OY;
	double x2 = TABLE_OX + cfg.width, y2 = TABLE_OY + cfg.height;
	double cx = (x1 + x2) / 2.0, cy = (y1 + y2) / 2.0;
	double gl = cx - cfg.goalWidth / 2.0, gr = cx + cfg.goalWidth / 2.0;
	const double board = 28.0;

	// Shadow
	glEnable(GL_BLEND);
	glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
	glColor4ub(0, 0, 0, 110);
	DrawRoundedRect(x1 - board + 12, y1 - board + 14, x2 + board + 12, y2 + board + 14, true, 30);
	glDisable(GL_BLEND);

	// Rounded frame
	glColor3ub(75, 80, 96);
	DrawRoundedRect(x1 - board, y1 - board, x2 + board, y2 + board, true, 30);
	glColor3ub(105, 112, 132);
	DrawRoundedRect(x1 - board + 5, y1 - board + 5, x2 + board - 5, y2 + board - 5, true, 26);

	// White panels set into the frame
	glColor3ub(245, 248, 255);
	const double pad = 9, panelLen = 90, gap = 30;

	// Left and right sides
	for (double y = y1 + 20; y + panelLen <= y2 - 20; y += panelLen + gap) {
		DrawRect(x1 - board + pad, y, x1 - pad, y + panelLen, true);
		DrawRect(x2 + pad, y, x2 + board - pad, y + panelLen, true);
	}
	// Top and bottom, left of the goal
	for (double x = x1 + 20; x + panelLen <= gl - 20; x += panelLen + gap) {
		DrawRect(x, y1 - board + pad, x + panelLen, y1 - pad, true);
		DrawRect(x, y2 + pad, x + panelLen, y2 + board - pad, true);
	}
	// Top and bottom, right of the goal
	for (double x = x2 - 20 - panelLen; x >= gr + 20; x -= panelLen + gap) {
		DrawRect(x, y1 - board + pad, x + panelLen, y1 - pad, true);
		DrawRect(x, y2 + pad, x + panelLen, y2 + board - pad, true);
	}

	// Playing surface
	glColor3ub(242, 246, 252);
	DrawRect(x1, y1, x2, y2, true);

	// Blue goal creases (washed out)
	double creaseR = cfg.goalWidth / 2.0 + 25;
	glColor3ub(130, 165, 225);
	DrawHalfDisc(cx, y1, creaseR, 1);
	DrawHalfDisc(cx, y2, creaseR, -1);
	glColor3ub(215, 228, 250);
	DrawHalfDisc(cx, y1, creaseR - 5, 1);
	DrawHalfDisc(cx, y2, creaseR - 5, -1);

	// Blue service lines (washed out)
	double blueTop = y1 + cfg.height * 0.30;
	double blueBot = y1 + cfg.height * 0.70;
	glColor3ub(130, 165, 225);
	DrawRect(x1, blueTop - 3, x2, blueTop + 3, true);
	DrawRect(x1, blueBot - 3, x2, blueBot + 3, true);

	// Center face-off circle, then the red center line on top (washed out)
	glColor3ub(225, 120, 120);
	DrawCircle(cx, cy, 72);
	glColor3ub(242, 246, 252);
	DrawCircle(cx, cy, 66);
	glColor3ub(225, 120, 120);
	DrawRect(x1, cy - 3, x2, cy + 3, true);

	// Four face-off circles: two columns, rows mirrored around the center line
	double leftX = x1 + cfg.width * 0.25;
	double rightX = x1 + cfg.width * 0.75;
	double rowTop = (y1 + blueTop) / 2.0;             // between top wall and top blue line
	double rowBot = (blueBot + y2) / 2.0;             // between bottom blue line and bottom wall
	DrawFaceoff(leftX, rowTop);
	DrawFaceoff(rightX, rowTop);
	DrawFaceoff(leftX, rowBot);
	DrawFaceoff(rightX, rowBot);

	// Dark border around the playing surface, with gaps at the goals
	glColor3ub(0, 0, 0);
	glLineWidth(8.0f);
	glBegin(GL_LINES);
	glVertex2d(x1, y1); glVertex2d(x1, y2);
	glVertex2d(x2, y1); glVertex2d(x2, y2);
	glVertex2d(x1, y1); glVertex2d(gl, y1);
	glVertex2d(gr, y1); glVertex2d(x2, y1);
	glVertex2d(x1, y2); glVertex2d(gl, y2);
	glVertex2d(gr, y2); glVertex2d(x2, y2);
	glEnd();
	glLineWidth(1.0f);
}

void Table::DrawCovers() const {
	double x1 = TABLE_OX, y1 = TABLE_OY;
	double x2 = TABLE_OX + cfg.width, y2 = TABLE_OY + cfg.height;
	double cx = (x1 + x2) / 2.0;
	double gl = cx - cfg.goalWidth / 2.0, gr = cx + cfg.goalWidth / 2.0;
	const double board = 28.0;
	double reach = board + 14;          // extends past the frame to hide the puck

	// Dark hoods over the goal mouths
	glColor3ub(25, 27, 34);
	DrawRect(gl-30, y1 - reach, gr+30, y1, true);
	DrawRect(gl-30, y2, gr+30, y2 + reach, true);

	// Lighter lip along the edge where the puck slides under
	glColor3ub(70, 75, 90);
	DrawRect(gl-30, y1 - 6, gr+30, y1, true);
	DrawRect(gl-30, y2, gr+30, y2 + 6, true);
}


// Human Mallet Functions 
void HumanMallet::Reset(const TableConfig& cfg) {
	s.radius = cfg.malletRadius;
	s.pos = { cfg.width / 2, cfg.height * 0.85 };
	s.vel = { 0,0 };
}

void HumanMallet::Update(double dt, int mouseX, int mouseY, const TableConfig& cfg) {

	// Convert mouse to table coordinates
	double mx = mouseX - TABLE_OX;
	double my = mouseY - TABLE_OY;

	// Clamp to human side
	if (mx < s.radius) mx = s.radius;
	if (mx > cfg.width - s.radius) mx = cfg.width - s.radius;
	if (my < cfg.height / 2 + s.radius) my = cfg.height / 2 + s.radius;
	if (my > cfg.height - s.radius) my = cfg.height - s.radius;

	// Movement step
	Vec2 target = { mx, my };
	Vec2 prev = s.pos;
	Vec2 step = target - prev;

	// Clamp movement speed
	double maxStep = cfg.maxHumanSpeed * dt;
	if (Length(step) > maxStep) {
		step = Normalize(step) * maxStep;
	}

	s.pos = s.pos + step;
	if (dt > 0) s.vel = step / dt;


}

void HumanMallet::Draw() const {
	double cx = s.pos.x + TABLE_OX;
	double cy = s.pos.y + TABLE_OY;

	DrawMallet(cx, cy, s.radius, BLUE);
}

Physics::Physics() {
	const TableConfig& cfg = table.GetConfig();
	puck.Reset({ cfg.width / 2, cfg.height / 2 }, cfg);
	human.Reset(cfg);
}

void Physics::ResetPuck(PhysicsEvent lastGoal) {
	const TableConfig& cfg = table.GetConfig();
	// Serve to the side that was just scored on, or the center if unknown
	double y = cfg.height / 2;
	if (lastGoal == EV_GOAL_HUMAN) y = cfg.height * 0.35;   // human scored, robot serves
	if (lastGoal == EV_GOAL_ROBOT) y = cfg.height * 0.65;   // robot scoreed, human serves
	Vec2 spawn = { cfg.width / 2, y };

	MalletState hm = human.GetState();
	double minDist = cfg.puckRadius + cfg.malletRadius + 20;
	if (Length(hm.pos - spawn) < minDist) {
		spawn.x = (hm.pos.x < cfg.width / 2) ? cfg.width * 0.75 : cfg.width * 0.25;
	}

	puck.Reset(spawn, cfg);
}

PhysicsEvent Physics::Step(double dt, int mouseX, int mouseY, const MalletState& robotMallet) {
	const TableConfig& cfg = table.GetConfig();

	int n = (int)ceil(dt / 0.002);
	if (n < 1) n = 1;

	double subdt = dt / n;

	PhysicsEvent result = EV_NONE;

	for (int i = 0; i < n; ++i) {
		human.Update(subdt, mouseX, mouseY, cfg);
		PhysicsEvent e = puck.Update(subdt, cfg);

		if (e == EV_GOAL_HUMAN || e == EV_GOAL_ROBOT) return e;

		if (puck.CollideWithMallet(human.GetState(), cfg)) e = EV_MALLET_HIT;
		if (puck.CollideWithMallet(robotMallet, cfg)) e = EV_MALLET_HIT;

		if (e == EV_MALLET_HIT) result = EV_MALLET_HIT;
		else if (e == EV_WALL_HIT && result == EV_NONE) result = EV_WALL_HIT;
	}

	return result;
}


void Physics::Draw() const {
	table.Draw();
	puck.Draw();
	human.Draw();
	table.DrawCovers();
}