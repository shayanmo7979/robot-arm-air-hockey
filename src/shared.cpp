#include <stdlib.h>
#include <stdio.h>
#include <iostream>
#include <math.h>
#include <random>
#include <vector>

#include "fssimplewindow.h"
#include "yssimplesound.h"
#include "ysglfontdata.h"
#include "shared.h"

Vec2 operator+(Vec2 a, Vec2 b) { return { a.x + b.x, a.y + b.y }; }
Vec2 operator-(Vec2 a, Vec2 b) { return { a.x - b.x, a.y - b.y }; }
Vec2 operator*(Vec2 a, Vec2 b) { return { a.x * b.x, a.y * b.y }; }
Vec2 operator*(Vec2 a, double s) { return { a.x * s, a.y * s }; }
Vec2 operator/(Vec2 a, Vec2 b) { return { a.x / b.x, a.y / b.y }; }
Vec2 operator/(Vec2 a, double s) { return { a.x / s, a.y / s }; }

double Dot(Vec2 a, Vec2 b) { return a.x * b.x + a.y * b.y; }
double Length(Vec2 a) { return sqrt(a.x * a.x + a.y * a.y); }

Vec2 Normalize(Vec2 a) {
	double L = Length(a);
	if (L == 0) return { 0, 0 };
	return { a.x / L, a.y / L };
}

double Clamp(double v, double lo, double hi) {
	return v < lo ? lo : (v > hi ? hi : v);
}

// Draw a filled circle at (cx, cy) of radius rad
void DrawCircle(double cx, double cy, double rad) {
	glBegin(GL_TRIANGLE_FAN);

	for (int i = 0; i < 64; i++)
	{
		double angle = (double)i * PI / 32.0;
		double x = cx + cos(angle) * rad;
		double y = cy + sin(angle) * rad;
		glVertex2d(x, y);
	}
	glEnd();
}

// Draw a rectangle from (x1, y1) to (x2, y2), filled based on bool fill
void DrawRect(double x1, double y1, double x2, double y2, bool fill) {
	if (fill) glBegin(GL_QUADS);

	else glBegin(GL_LINE_LOOP);

	glVertex2d(x1, y1);
	glVertex2d(x2, y1);
	glVertex2d(x2, y2);
	glVertex2d(x1, y2);

	glEnd();
}

// Draw a rectangle with rounded corners from (x1, y1) to (x2, y2) with corner radius r
void DrawRoundedRect(double x1, double y1, double x2, double y2, bool fill, double r) {
	DrawRect(x1, y1 + r, x2, y2 - r, fill);
	DrawRect(x1 + r, y1, x2 - r, y2, fill);
	DrawCircle(x1 + r, y1 + r, r);
	DrawCircle(x1 + r, y2 - r, r);
	DrawCircle(x2 - r, y1 + r, r);
	DrawCircle(x2 - r, y2 - r, r);
}

// Draw a rectangle with a color gradient from top to bottom with center (x,y), width w, height h
// Use gl blend to make gradient from topCol at top to botCol at bottom
void DrawGradientRect(double x, double y, double w, double h,
	const int topCol[3], const int botCol[3])
{
	glShadeModel(GL_SMOOTH);
	glBegin(GL_QUADS);
	glColor3ub(topCol[0], topCol[1], topCol[2]);
	glVertex2i(x, y);
	glVertex2i(x + w, y);
	glColor3ub(botCol[0], botCol[1], botCol[2]);
	glVertex2i(x + w, y + h);
	glVertex2i(x, y + h);
	glEnd();
	glShadeModel(GL_FLAT);
}

// Draw a generic quadrilateral shape (used for trapezoid perspective road in front view)
void DrawQuad(double x1, double y1, double x2, double y2,
	double x3, double y3, double x4, double y4) {
	glBegin(GL_QUADS);
	glVertex2d(x1, y1);
	glVertex2d(x2, y2);
	glVertex2d(x3, y3);
	glVertex2d(x4, y4);
	glEnd();
}

// Shaded top-down mallet. (cx, cy) are in the caller's current drawing coordinates.
void DrawMallet(double cx, double cy, double r, MalletCol mallet) {

	// 1. Shadow, offset down and right (same for both colors)
	glColor3ub(150, 150, 150);
	DrawCircle(cx + r * 0.12, cy + r * 0.12, r);

	if (mallet == BLUE) {
		// 2. Outer base
		glColor3ub(0, 0, 110);
		DrawCircle(cx, cy, r);

		// 3. Rim, shifted toward the light (up-left)
		glColor3ub(40, 60, 220);
		DrawCircle(cx - r * 0.03, cy - r * 0.03, r * 0.92);

		// 4. Flat top
		glColor3ub(0, 0, 160);
		DrawCircle(cx, cy, r * 0.72);

		// 5. Knob
		glColor3ub(30, 70, 255);
		DrawCircle(cx - r * 0.04, cy - r * 0.04, r * 0.40);

		// 6. Knob edge and highlight
		glColor3ub(0, 30, 170);
		DrawCircle(cx + r * 0.03, cy + r * 0.03, r * 0.22);
		glColor3ub(150, 190, 255);
		DrawCircle(cx - r * 0.10, cy - r * 0.10, r * 0.12);
	}
	else {
		// 2. Outer base
		glColor3ub(110, 0, 0);
		DrawCircle(cx, cy, r);

		// 3. Rim
		glColor3ub(220, 60, 40);
		DrawCircle(cx - r * 0.03, cy - r * 0.03, r * 0.92);

		// 4. Flat top
		glColor3ub(160, 0, 0);
		DrawCircle(cx, cy, r * 0.72);

		// 5. Knob
		glColor3ub(255, 70, 30);
		DrawCircle(cx - r * 0.04, cy - r * 0.04, r * 0.40);

		// 6. Knob edge and highlight
		glColor3ub(170, 30, 0);
		DrawCircle(cx + r * 0.03, cy + r * 0.03, r * 0.22);
		glColor3ub(255, 190, 150);
		DrawCircle(cx - r * 0.10, cy - r * 0.10, r * 0.12);
	}
}

// Return a random number in a range between min and max
double RandRange(double min, double max) {
	return min + double(rand()) * (max - min) / RAND_MAX;
}

// Sounds
static YsSoundPlayer soundPlayer;
static YsSoundPlayer::SoundData malletHitSnd, wallHitSnd, postHitSnd, goalHumanSnd, goalRobotSnd, winSnd, loseSnd;

static bool LoadOne(YsSoundPlayer::SoundData& snd, const char* path) {
	if (YSOK != snd.LoadWav(path)) {
		printf("Sound FAILED to load: %s\n", path);
		return false;
	}
	printf("Sound loaded: %s\n", path);
	return true;
}

bool InitSounds() {
	soundPlayer.MakeCurrent();
	soundPlayer.Start();

	bool ok = true;
	ok &= LoadOne(malletHitSnd, "assets/sounds/mallet_hit.wav");
	ok &= LoadOne(wallHitSnd, "assets/sounds/wall_hit.wav");
	ok &= LoadOne(postHitSnd, "assets/sounds/post_hit.wav");
	ok &= LoadOne(goalHumanSnd, "assets/sounds/goal_horn.wav");
	ok &= LoadOne(goalRobotSnd, "assets/sounds/robot_goal.wav");
	ok &= LoadOne(winSnd, "assets/sounds/win.wav");
	ok &= LoadOne(loseSnd, "assets/sounds/lose.wav");
	return ok;
}

void PlaySoundForEvent(PhysicsEvent e) {
	switch (e) {
	case EV_MALLET_HIT: soundPlayer.PlayOneShot(malletHitSnd); break;
	case EV_WALL_HIT:   soundPlayer.PlayOneShot(wallHitSnd);   break;
	case EV_POST_HIT:	soundPlayer.PlayOneShot(postHitSnd);   break;
	case EV_GOAL_HUMAN: soundPlayer.PlayOneShot(goalHumanSnd); break;
	case EV_GOAL_ROBOT: soundPlayer.PlayOneShot(goalRobotSnd); break;
	default: break;
	}
}

void PlayWinSound() { soundPlayer.PlayOneShot(winSnd); }
void PlayLoseSound() { soundPlayer.PlayOneShot(loseSnd); }

void KeepSoundsPlaying() { soundPlayer.KeepPlaying(); }
void ShutdownSounds() { soundPlayer.End(); }