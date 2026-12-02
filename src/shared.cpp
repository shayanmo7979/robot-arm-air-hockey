#include <stdlib.h>
#include <stdio.h>
#include <math.h>
#include <algorithm>

#include "fssimplewindow.h"
#include "yssimplesound.h"
#include "shared.h"

Vec2 operator+(Vec2 a, Vec2 b) { return { a.x + b.x, a.y + b.y }; }
Vec2 operator-(Vec2 a, Vec2 b) { return { a.x - b.x, a.y - b.y }; }
Vec2 operator*(Vec2 a, Vec2 b) { return { a.x * b.x, a.y * b.y }; }
Vec2 operator*(Vec2 a, double s) { return { a.x * s, a.y * s }; }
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

// Draw a rectangle with top-left corner (x, y), width w and height h, shaded from topCol at the top to botCol at the bottom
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

// Draw a filled quadrilateral through four corners, in order
void DrawQuad(double x1, double y1, double x2, double y2,
	double x3, double y3, double x4, double y4) {
	glBegin(GL_QUADS);
	glVertex2d(x1, y1);
	glVertex2d(x2, y2);
	glVertex2d(x3, y3);
	glVertex2d(x4, y4);
	glEnd();
}

// Shaded top-down mallet (cx, cy) are in the caller's current drawing coordinates
void DrawMallet(double cx, double cy, double r, MalletCol mallet) {

	// Player mallet
	if (mallet == BLUE) {
		// Shadow, small offset down and right 
		glColor3ub(150, 150, 150);
		DrawCircle(cx + r * 0.08, cy + r * 0.08, r);

		// Outer base
		glColor3ub(0, 0, 110);
		DrawCircle(cx, cy, r);

		// Rim
		glColor3ub(40, 60, 220);
		DrawCircle(cx, cy, r * 0.92);

		// Flat top
		glColor3ub(0, 0, 160);
		DrawCircle(cx, cy, r * 0.72);

		// Knob
		glColor3ub(30, 70, 255);
		DrawCircle(cx, cy, r * 0.40);

		// Knob edge, then a small highlight for 3d effect
		glColor3ub(0, 30, 170);
		DrawCircle(cx, cy, r * 0.22);
		glColor3ub(150, 190, 255);
		DrawCircle(cx - r * 0.06, cy - r * 0.06, r * 0.10);
	}

	// Robot mallet, no shadow (taken care of by those drawing functions)
	else {
		// Outer base
		glColor3ub(110, 0, 0);
		DrawCircle(cx, cy, r);

		// Rim
		glColor3ub(220, 60, 40);
		DrawCircle(cx, cy, r * 0.92);

		// Flat top
		glColor3ub(160, 0, 0);
		DrawCircle(cx, cy, r * 0.72);

		// Knob
		glColor3ub(255, 70, 30);
		DrawCircle(cx, cy, r * 0.40);

		// Knob edge, then a small highlight
		glColor3ub(170, 30, 0);
		DrawCircle(cx, cy, r * 0.22);
		glColor3ub(255, 190, 150);
		DrawCircle(cx - r * 0.06, cy - r * 0.06, r * 0.10);
	}
}

// Return a random number in a range between min and max
double RandRange(double min, double max) {
	return min + double(rand()) * (max - min) / RAND_MAX;
}

double GetViewScale() {
	int wid, hei;
	FsGetWindowSize(wid, hei);
	if (wid <= 0 || hei <= 0) {
		return 1.0;
	}
	double s = std::min((double)wid / VIEW_MIN_WID, (double)hei / VIEW_MIN_HEI);
	return std::min(s, 1.0);
}

void GetViewSize(int& wid, int& hei) {
	FsGetWindowSize(wid, hei);
	double s = GetViewScale();
	wid = (int)(wid / s);
	hei = (int)(hei / s);
}

void WindowToView(int& x, int& y) {
	double s = GetViewScale();
	x = (int)(x / s);
	y = (int)(y / s);
}

void SetViewProjection() {
	int winWid, winHei, viewWid, viewHei;
	FsGetWindowSize(winWid, winHei);
	GetViewSize(viewWid, viewHei);
	glViewport(0, 0, winWid, winHei);
	glMatrixMode(GL_PROJECTION);
	glLoadIdentity();
	glOrtho(0, (double)viewWid, (double)viewHei, 0, -1, 1);
	glMatrixMode(GL_MODELVIEW);
	glLoadIdentity();
}

// Sounds
static YsSoundPlayer soundPlayer;
static YsSoundPlayer::SoundData malletHitSnd, wallHitSnd, postHitSnd, goalHumanSnd, goalRobotSnd, winSnd, loseSnd;

// Load single sound and return error message if failed to load or confirmation that sound loaded
static bool LoadOne(YsSoundPlayer::SoundData& snd, const char* path) {
	if (YSOK != snd.LoadWav(path)) {
		printf("Sound FAILED to load: %s\n", path);
		return false;
	}
	printf("Sound loaded: %s\n", path);
	return true;
}

// Load sounds from assets folder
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

// Play collision sound based on collision event with oneshot player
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

// One shot the win sound
void PlayWinSound() { soundPlayer.PlayOneShot(winSnd); }

// One shot the lose sound
void PlayLoseSound() { soundPlayer.PlayOneShot(loseSnd); }

void KeepSoundsPlaying() { soundPlayer.KeepPlaying(); }
void ShutdownSounds() {
	YsSoundPlayer::SoundData* sounds[] = { &malletHitSnd, &wallHitSnd, &postHitSnd, &goalHumanSnd, &goalRobotSnd, &winSnd, &loseSnd };
	for (YsSoundPlayer::SoundData* snd : sounds) {
		snd->CleanUp();
	}
	soundPlayer.End();
}