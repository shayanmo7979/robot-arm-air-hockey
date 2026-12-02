#include <stdio.h>
#include <string.h>
#include <math.h>
#include <algorithm>

#include "fssimplewindow.h"
#include "ysglfontdata.h"
#include "title.h"

const int ITEM_WIDTH = 520;
const int CARD_HEIGHT = 130;
const int BUTTON_HEIGHT = 60;
const int ITEM_GAP = 18;
const int MENU_TOP = 280;
const int PREVIEW_PAD = 10;
const int PREVIEW_WID = 160;

const Vec2 PREVIEW_TARGETS[] = {{150, 110}, {420, 200}, {275, 250}, {120, 220}, {400, 80}, {275, 160}};
const int NUM_PREVIEW_TARGETS = sizeof(PREVIEW_TARGETS) / sizeof(PREVIEW_TARGETS[0]);
const double PREVIEW_RETARGET = 1.1;

static void LevelColor(Difficulty level, double k)
{
	const int col[3][3] = {{70, 200, 110}, {240, 190, 50}, {235, 70, 60}};
	glColor3ub((unsigned char)(col[level][0] * k), (unsigned char)(col[level][1] * k), (unsigned char)(col[level][2] * k));
}

static void DrawCenteredText(const char *str, int cx, int baseY, int charWid, void (*drawFunc)(const char[]))
{
	int textWid = (int)strlen(str) * charWid;
	glRasterPos2i(cx - textWid / 2, baseY);
	drawFunc(str);
}

TitleScreen::TitleScreen() : previewArm(previewCfg), previewMobile(previewCfg)
{
	Initialize();
}

static void DrawRing(double cx, double cy, double rad)
{
	glBegin(GL_LINE_LOOP);
	for (int i = 0; i < 128; i++)
	{
		double a = (double)i * PI / 64.0;
		glVertex2d(cx + cos(a) * rad, cy + sin(a) * rad);
	}
	glEnd();
}

static void DrawBackground(int wid, int hei)
{
	const int top[3] = {46, 26, 96};
	const int mid[3] = {16, 24, 64};
	const int bot[3] = {6, 8, 22};
	DrawGradientRect(0, 0, wid, hei / 2, top, mid);
	DrawGradientRect(0, hei / 2, wid, hei - hei / 2, mid, bot);

	double cx = wid / 2.0;
	glEnable(GL_BLEND);
	glBlendFunc(GL_SRC_ALPHA, GL_ONE);
	glShadeModel(GL_SMOOTH);
	glBegin(GL_TRIANGLE_FAN);
	glColor4ub(80, 160, 255, 70);
	glVertex2d(cx, 150);
	glColor4ub(80, 160, 255, 0);
	for (int i = 0; i <= 64; i++)
	{
		double a = (double)i * PI / 32.0;
		glVertex2d(cx + cos(a) * 420.0, 150 + sin(a) * 300.0);
	}
	glEnd();
	glShadeModel(GL_FLAT);

	glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
	double cy = hei * 0.55;
	glLineWidth(4);
	glColor4ub(120, 170, 255, 28);
	DrawRing(cx, cy, 380.0);
	DrawRing(cx, cy, 70.0);
	glBegin(GL_LINES);
	glVertex2d(0, cy);
	glVertex2d(cx - 380.0, cy);
	glVertex2d(cx + 380.0, cy);
	glVertex2d(wid, cy);
	glEnd();
	glColor4ub(255, 90, 80, 22);
	glBegin(GL_LINES);
	glVertex2d(0, hei * 0.18);
	glVertex2d(wid, hei * 0.18);
	glVertex2d(0, hei * 0.92);
	glVertex2d(wid, hei * 0.92);
	glEnd();
	glLineWidth(1);
	glDisable(GL_BLEND);
}

void TitleScreen::Initialize(void)
{
	endState = ENDSTATE_NONE;
	cursor = ITEM_START;
	previewArm.SetDifficulty(difficulty);
	previewMobile.SetDifficulty(difficulty);
	previewArm.Reset();
	previewMobile.Reset();
	previewTimer = 0.0;
	FsPassedTime();
}

Robot &TitleScreen::PreviewRobot(void)
{
	if (ROBOT_ARM == robotChoice)
	{
		return previewArm;
	}
	return previewMobile;
}

const Robot &TitleScreen::PreviewRobot(void) const
{
	if (ROBOT_ARM == robotChoice)
	{
		return previewArm;
	}
	return previewMobile;
}

void TitleScreen::UpdateAnimation(double dt)
{
	time += dt;
	for (int item = 0; item < NUM_ITEMS; ++item)
	{
		double target = (item == cursor ? 14.0 : 0.0);
		slide[item] += (target - slide[item]) * std::min(1.0, 12.0 * dt);
	}

	previewTimer -= dt;
	if (previewTimer <= 0.0)
	{
		previewTimer = PREVIEW_RETARGET;
		previewIndex = (previewIndex + 1) % NUM_PREVIEW_TARGETS;
		PreviewRobot().CommandMoveTo(PREVIEW_TARGETS[previewIndex]);
	}
	PreviewRobot().Update(dt);
}

const char *TitleScreen::RobotName(RobotChoice choice)
{
	switch (choice)
	{
	case ROBOT_ARM:
		return "Robot Arm";
	case ROBOT_MOBILE:
		return "Mobile Robot";
	}
	return "?";
}

const char *TitleScreen::DifficultyName(Difficulty level)
{
	switch (level)
	{
	case EASY:
		return "Easy";
	case MEDIUM:
		return "Medium";
	case HARD:
		return "Hard";
	}
	return "?";
}

void TitleScreen::Activate(int item, int dir)
{
	switch (item)
	{
	case ITEM_ROBOT:
		robotChoice = (ROBOT_ARM == robotChoice ? ROBOT_MOBILE : ROBOT_ARM);
		PreviewRobot().Reset();
		previewTimer = 0.0;
		break;
	case ITEM_DIFFICULTY:
	{
		int level = ((int)difficulty + dir + 3) % 3;
		difficulty = (Difficulty)level;
		previewArm.SetDifficulty(difficulty);
		previewMobile.SetDifficulty(difficulty);
		break;
	}
	case ITEM_START:
		endState = ENDSTATE_START_GAME;
		break;
	case ITEM_QUIT:
		endState = ENDSTATE_QUIT;
		break;
	}
}

void TitleScreen::GetItemBox(int item, int &x1, int &y1, int &x2, int &y2) const
{
	int wid, hei;
	GetViewSize(wid, hei);
	x1 = (wid - ITEM_WIDTH) / 2;
	x2 = x1 + ITEM_WIDTH;
	y1 = MENU_TOP;
	for (int i = 0; i < item; ++i)
	{
		y1 += (i <= ITEM_DIFFICULTY ? CARD_HEIGHT : BUTTON_HEIGHT) + ITEM_GAP;
	}
	y2 = y1 + (item <= ITEM_DIFFICULTY ? CARD_HEIGHT : BUTTON_HEIGHT);
}

int TitleScreen::ItemAt(int mx, int my) const
{
	for (int item = 0; item < NUM_ITEMS; ++item)
	{
		int x1, y1, x2, y2;
		GetItemBox(item, x1, y1, x2, y2);
		if (x1 <= mx && mx <= x2 && y1 <= my && my <= y2)
		{
			return item;
		}
	}
	return -1;
}

void TitleScreen::RunOneStep(void)
{
	FsPollDevice();
	auto key = FsInkey();

	double dt = (double)FsPassedTime() / 1000.0;
	if (dt > 0.05) { dt = 0.05; }
	UpdateAnimation(dt);

	if (FSKEY_ESC == key || FSKEY_Q == key)
	{
		endState = ENDSTATE_QUIT;
	}
	else if (FSKEY_S == key)
	{
		endState = ENDSTATE_START_GAME;
	}
	else if (FSKEY_UP == key)
	{
		cursor = (cursor + NUM_ITEMS - 1) % NUM_ITEMS;
	}
	else if (FSKEY_DOWN == key)
	{
		cursor = (cursor + 1) % NUM_ITEMS;
	}
	else if (FSKEY_LEFT == key && cursor <= ITEM_DIFFICULTY)
	{
		Activate(cursor, -1);
	}
	else if (FSKEY_RIGHT == key && cursor <= ITEM_DIFFICULTY)
	{
		Activate(cursor, +1);
	}
	else if (FSKEY_ENTER == key || FSKEY_SPACE == key)
	{
		Activate(cursor, +1);
	}

	int lb, mb, rb, mx, my;
	for (;;)
	{
		int evt = FsGetMouseEvent(lb, mb, rb, mx, my);
		if (FSMOUSEEVENT_NONE == evt)
		{
			break;
		}
		WindowToView(mx, my);
		int item = ItemAt(mx, my);
		if (0 <= item)
		{
			cursor = item;   // hover highlights
			if (FSMOUSEEVENT_LBUTTONDOWN == evt)
			{
				Activate(item, +1);
			}
		}
	}
}

void TitleScreen::Render(void) const
{
	int wid, hei;
	GetViewSize(wid, hei);
	int cx = wid / 2;

	glClearColor(0.05f, 0.06f, 0.12f, 1.0f);
	glClear(GL_DEPTH_BUFFER_BIT | GL_COLOR_BUFFER_BIT);
	DrawBackground(wid, hei);

	// Title
	glColor3ub(255, 255, 255);
	DrawCenteredText("AIR HOCKEY", cx, 150, 32, YsGlDrawFontBitmap32x48);
	glColor3ub(170, 190, 220);
	DrawCenteredText("Human vs Robot", cx, 200, 16, YsGlDrawFontBitmap16x20);

	for (int item = 0; item < NUM_ITEMS; ++item)
	{
		DrawCard(item);
	}

	glColor3ub(170, 190, 220);
	DrawCenteredText("UP/DOWN: move   LEFT/RIGHT: change", cx, hei - 60, 8, YsGlDrawFontBitmap8x12);
	DrawCenteredText("ENTER: select   S: start   ESC: quit", cx, hei - 40, 8, YsGlDrawFontBitmap8x12);
	DrawCenteredText("Mouse: click to change or select", cx, hei - 20, 8, YsGlDrawFontBitmap8x12);

	FsSwapBuffers();
}

void TitleScreen::DrawCard(int item) const
{
	int x1, y1, x2, y2;
	GetItemBox(item, x1, y1, x2, y2);
	int off = (int)slide[item];
	x1 += off;
	x2 += off;
	bool selected = (item == cursor);
	int cy = (y1 + y2) / 2;

	glEnable(GL_BLEND);
	glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
	glColor4ub(0, 0, 0, 90);
	DrawRoundedRect(x1 + 6, y1 + 8, x2 + 6, y2 + 8, true, 12);
	glDisable(GL_BLEND);

	if (ITEM_START == item)
	{
		double pulse = 0.5 + 0.5 * sin(time * 4.0);
		if (selected)
		{
			glColor3ub(255, 200, 170);
			DrawRoundedRect(x1 - 3, y1 - 3, x2 + 3, y2 + 3, true, 14);
		}
		glColor3ub((unsigned char)(220 + 35 * pulse), (unsigned char)(75 + 40 * pulse), (unsigned char)(55 + 30 * pulse));
		DrawRoundedRect(x1, y1, x2, y2, true, 12);
		glColor3ub(255, 255, 255);
		DrawCenteredText("START", (x1 + x2) / 2, cy + 10, 16, YsGlDrawFontBitmap16x20);
	}
	else
	{
		if (selected)
		{
			glColor3ub(90, 160, 255);
		}
		else
		{
			glColor3ub(60, 68, 90);
		}
		DrawRoundedRect(x1 - 2, y1 - 2, x2 + 2, y2 + 2, true, 13);
		glColor3ub(30, 34, 48);
		DrawRoundedRect(x1, y1, x2, y2, true, 12);

		if (ITEM_QUIT == item)
		{
			glColor3ub(200, 205, 215);
			DrawCenteredText("QUIT", (x1 + x2) / 2, cy + 10, 16, YsGlDrawFontBitmap16x20);
		}
		else
		{
			int boxHei = CARD_HEIGHT - 2 * PREVIEW_PAD;
			int px = x1 + PREVIEW_PAD;
			int py = y1 + PREVIEW_PAD;
			int tx = px + PREVIEW_WID + 20;
			const char *label, *value, *desc;
			if (ITEM_ROBOT == item)
			{
				DrawRobotPreview(px, py, PREVIEW_WID, boxHei);
				label = "OPPONENT";
				value = RobotName(robotChoice);
				desc = (ROBOT_ARM == robotChoice ? "2-link arm on a pedestal" : "4-wheel omni-drive base");
				glColor3ub(255, 255, 255);
			}
			else
			{
				DrawDifficultyPreview(px, py, PREVIEW_WID, boxHei);
				label = "DIFFICULTY";
				value = DifficultyName(difficulty);
				const char *descs[] = {"Slow robot, gentle shots", "Quicker robot, solid shots", "Fast robot, precise shots"};
				desc = descs[difficulty];
				LevelColor(difficulty, 1.0);
			}

			glRasterPos2i(tx, y1 + 66);
			YsGlDrawFontBitmap16x20(value);

			glColor3ub(130, 150, 185);
			glRasterPos2i(tx, y1 + 30);
			YsGlDrawFontBitmap8x12(label);
			glColor3ub(170, 180, 200);
			glRasterPos2i(tx, y1 + 100);
			YsGlDrawFontBitmap8x12(desc);

			glColor3ub(selected ? 90 : 70, selected ? 160 : 80, selected ? 255 : 105);
			glRasterPos2i(x2 - 50, y1 + 66);
			YsGlDrawFontBitmap16x20("<>");
		}
	}

	if (selected)
	{
		DrawSelector(x1 - 34, cy);
	}
}

void TitleScreen::DrawRobotPreview(int x, int y, int w, int h) const
{
	const double viewTop = -100.0;
	double s = (double)w / previewCfg.width;
	double viewBottom = viewTop + h / s;

	glColor3ub(18, 20, 28);
	DrawRoundedRect(x, y, x + w, y + h, true, 8);

	int winWid, winHei;
	FsGetWindowSize(winWid, winHei);
	double vs = GetViewScale();
	glEnable(GL_SCISSOR_TEST);
	glScissor((int)(x * vs), winHei - (int)((y + h) * vs), (int)(w * vs), (int)(h * vs));

	glPushMatrix();
	glTranslated(x, y - viewTop * s, 0.0);
	glScaled(s, s, 1.0);

	glColor3ub(242, 246, 252);
	DrawRect(0, 0, previewCfg.width, viewBottom, true);
	glColor3ub(25, 27, 34);
	double gl = previewCfg.width / 2.0 - previewCfg.goalWidth / 2.0;
	double gr = previewCfg.width / 2.0 + previewCfg.goalWidth / 2.0;
	DrawRect(0, -14, gl, 0, true);
	DrawRect(gr, -14, previewCfg.width, 0, true);
	glColor3ub(200, 215, 238);
	DrawRect(0, 80, previewCfg.width, 86, true);

	PreviewRobot().Draw();

	glPopMatrix();
	glDisable(GL_SCISSOR_TEST);
}

void TitleScreen::DrawDifficultyPreview(int x, int y, int w, int h) const
{
	glColor3ub(18, 20, 28);
	DrawRoundedRect(x, y, x + w, y + h, true, 8);

	double cx = x + w / 2.0;
	double py = y + h / 2.0;
	for (int i = 0; i < 3; ++i)
	{
		double cxi = cx + (i - 1) * 44.0;
		if (i <= (int)difficulty)
		{
			double glow = 0.85 + 0.15 * sin(time * 5.0 + i);
			LevelColor(difficulty, glow);
			DrawCircle(cxi, py, 17.0);
			LevelColor(difficulty, 0.7);
			DrawCircle(cxi, py, 12.0);
		}
		else
		{
			glColor3ub(55, 60, 78);
			DrawCircle(cxi, py, 17.0);
			glColor3ub(35, 38, 52);
			DrawCircle(cxi, py, 12.0);
		}
	}
}

void TitleScreen::DrawSelector(int x, int cy) const
{
	double bx = x + 3.0 * sin(time * 6.0);
	glColor3ub(0, 0, 255);
	DrawCircle(bx, cy, 15.0);
	glColor3ub(0, 0, 125);
	DrawCircle(bx, cy, 12.5);
	glColor3ub(80, 120, 255);
	DrawCircle(bx, cy, 5.5);
}
