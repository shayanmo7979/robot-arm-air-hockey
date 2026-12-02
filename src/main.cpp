#include <stdio.h>
#include <string.h>
#include <thread>
#include <chrono>

#include "fssimplewindow.h"
#include "ysglfontdata.h"
#include "shared.h"
#include "robot.h"
#include "robotarm.h"
#include "mobile_robot.h"
#include "opponent.h"
#include "table_puck.h"
#include "title.h"
#include "crowd.h"

const int WINDOW_WID = 750;
const int WINDOW_HEI = 1200;

const int WIN_SCORE = 7;                    // first to 7 goals wins
const double GOAL_PAUSE = 3.0;              // seconds the "GOAL!" message stays up before the serve
const double GAME_OVER_PAUSE = 12.0;         // seconds the result stays up before going back to the title
const int NUM_SUBSTEP = 4;                  // robot + physics sub-steps per frame, so the paddle velocity is smooth
const double PREDICT_HORIZON = 2.0;         // seconds of puck path the opponent looks ahead
const double PREDICT_DT = 1.0 / 120.0;      // spacing of the predicted puck samples


const int ARM_OVERHANG = 230;               // room above the table for the arm's elbow
const int BOTTOM_MARGIN = 30;
const int SIDE_MARGIN = 20;
const int PANEL_GAP = 40;                   // space between the table and the score panel
const int PANEL_WID = 460;

// Sound 
const double MALLET_SOUND_COOLDOWN = 0.1;   // minimum gap between mallet hit sounds
const double SOUND_COOLDOWN = 0.1;          // minimum gap between wall/post hit sounds

class GameScreen
{
public:
	Physics physics;
	RobotArm arm;
	MobileRobot mobile;
	OpponentLogic opponent;
	Crowd crowd;

	Robot* robot = &arm;
	TitleScreen::RobotChoice robotChoice = TitleScreen::ROBOT_ARM;
	Difficulty difficulty = MEDIUM;
	bool term = false;

	int humanScore = 0;
	int robotScore = 0;
	PhysicsEvent lastGoal = EV_NONE;
	double pauseTimer = 0.0;                // > 0 while a goal message is shown (play is frozen)
	bool gameOver = false;
	const char* message = "";
	bool showDebug = false;                 // D key: opponent's defense line, shots and target
	double soundCooldown = 0.0;             // stops hit sounds from rapid repeat
	double malletSoundCooldown = 0.0;

	GameScreen();
	void Initialize(TitleScreen::RobotChoice choice, Difficulty level);
	bool Terminate(void) const;
	void RunOneStep(void);
	void Render(void) const;

private:
	void PlayOneStep(double dt);
	void OnGoal(PhysicsEvent ev);
	void Serve(void);
	void DrawMessage(const char* msg) const;
	void DrawHud(void) const;
	void GetLayoutOffset(int& dx, int& dy) const;
};

GameScreen::GameScreen() :
	arm(physics.GetConfig()), mobile(physics.GetConfig()), opponent(physics.GetConfig())
{
}

void GameScreen::Initialize(TitleScreen::RobotChoice choice, Difficulty level)
{
	term = false;
	robotChoice = choice;
	difficulty = level;

	if (TitleScreen::ROBOT_ARM == choice)
	{
		robot = &arm;
	}
	else
	{
		robot = &mobile;
	}

	robot->SetDifficulty(level);
	robot->Reset();
	opponent.SetAggressive(TitleScreen::ROBOT_ARM == choice);
	opponent.SetDifficulty(level);
	opponent.Reset();
	physics.ResetPuck(EV_NONE);

	humanScore = 0;
	robotScore = 0;
	lastGoal = EV_NONE;
	pauseTimer = 0.0;
	gameOver = false;
	message = "";
	soundCooldown = 0.0;
	crowd.Reset();
	FsPassedTime();

	printf("Game start: %s, %s\n", TitleScreen::RobotName(choice), TitleScreen::DifficultyName(level));
}

bool GameScreen::Terminate(void) const
{
	return term;
}

void GameScreen::RunOneStep(void)
{
	FsPollDevice();
	auto key = FsInkey();
	if (FSKEY_ESC == key)
	{
		term = true;
		return;
	}

	double dt = (double)FsPassedTime() / 1000.0;
	if (dt > 0.05) { dt = 0.05; }

	const TableConfig& cfg = physics.GetConfig();
	int wid, hei, dx, dy;
	GetViewSize(wid, hei);
	GetLayoutOffset(dx, dy);
	crowd.Layout(wid, hei, (int)TABLE_OX + dx, (int)TABLE_OY + dy, (int)cfg.width, (int)cfg.height);
	crowd.Update(dt, physics.GetPuck().s.pos.y, cfg.height);

	if (gameOver)
	{
		// Show the result, then go back to the title (any of SPACE / ENTER also skips the wait)
		pauseTimer = pauseTimer - dt;
		if (pauseTimer <= 0.0 || key == FSKEY_SPACE || key == FSKEY_ENTER)
		{
			term = true;
		}
		return;
	}

	if (pauseTimer > 0.0)
	{
		// Goal pause: play is frozen, then the puck is served to whoever was scored on
		pauseTimer = pauseTimer - dt;
		if (pauseTimer <= 0.0)
		{
			Serve();
		}
		return;
	}

	if (key == FSKEY_D)
	{
		showDebug = !showDebug;
	}

	if (key == FSKEY_R)
	{
		// Re-serve a stuck puck (e.g. pushed into a corner): no score change
		lastGoal = EV_NONE;
		Serve();
		return;
	}

	PlayOneStep(dt);
}

// One frame of play, in the order from the conceptual design:
// opponent decision -> robot motion -> puck physics -> events and scoring.
void GameScreen::PlayOneStep(double dt)
{
	soundCooldown -= dt;
	malletSoundCooldown -= dt;

	PuckState puck = physics.GetPuck().s;
	MalletState human = physics.GetHumanState();
	PuckPath path = PredictPuckPath(puck, physics.GetConfig(), PREDICT_HORIZON, PREDICT_DT);
	opponent.Update(*robot, puck, human, path, dt);

	int lb;
	int mb;
	int rb;
	int mouseX;
	int mouseY;
	FsGetMouseState(lb, mb, rb, mouseX, mouseY);
	WindowToView(mouseX, mouseY);
	int dx, dy;
	GetLayoutOffset(dx, dy);
	mouseX -= dx;
	mouseY -= dy;

	// The robot moves in the same sub-steps as the puck, so the paddle velocity the puck sees is right
	double h = dt / NUM_SUBSTEP;
	for (int i = 0; i < NUM_SUBSTEP; i++)
	{
		robot->Update(h);
		PhysicsEvent ev = physics.Step(h, mouseX, mouseY, robot->GetPaddleState());
		opponent.OnPhysicsEvent(ev);
		if (ev == EV_GOAL_HUMAN || ev == EV_GOAL_ROBOT)
		{
			OnGoal(ev);
			return;
		}

		// Play sounds for collisions that occur
		if (ev == EV_MALLET_HIT && malletSoundCooldown <= 0.0)
		{
			PlaySoundForEvent(ev);
			malletSoundCooldown = MALLET_SOUND_COOLDOWN;
		}

		else if ((ev == EV_WALL_HIT || ev == EV_POST_HIT) && soundCooldown <= 0.0)
		{
			PlaySoundForEvent(ev);
			soundCooldown = SOUND_COOLDOWN;
		}
	}
}

// EV_GOAL_HUMAN: the puck went into the robot's goal (top), so the human scores.
void GameScreen::OnGoal(PhysicsEvent ev)
{
	lastGoal = ev;
	if (ev == EV_GOAL_HUMAN)
	{
		humanScore++;
		message = "YOU SCORE!";
	}
	else
	{
		robotScore++;
		message = "ROBOT SCORES!";
	}
	printf("Goal: You %d - %d Robot\n", humanScore, robotScore);

	if (humanScore >= WIN_SCORE)
	{
		gameOver = true;
		message = "YOU WIN!";
		PlayWinSound();                 // replaces the goal sound
		pauseTimer = GAME_OVER_PAUSE;
	}
	else if (robotScore >= WIN_SCORE)
	{
		gameOver = true;
		message = "ROBOT WINS!";
		PlayLoseSound();                // replaces the goal sound
		pauseTimer = GAME_OVER_PAUSE;
	}
	else
	{
		PlaySoundForEvent(ev);          // normal goal horn / buzzer
		pauseTimer = GOAL_PAUSE;
	}
	crowd.OnGoal(ev, gameOver);
}

// After a goal: puck, robot and opponent all reset together
void GameScreen::Serve(void)
{
	physics.ResetPuck(lastGoal);
	robot->Reset();
	opponent.Reset();
	message = "";
}

void GameScreen::Render(void) const
{
	glClearColor(0.05f, 0.06f, 0.09f, 1.0f);
	glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

	int wid, hei;
	GetViewSize(wid, hei);
	const int bgTop[3] = { 22, 26, 40 };
	const int bgBot[3] = { 8, 10, 16 };
	DrawGradientRect(0, 0, wid, hei, bgTop, bgBot);
	crowd.Draw();

	int dx, dy;
	GetLayoutOffset(dx, dy);
	glPushMatrix();
	glTranslated(dx, dy, 0.0);

	physics.Draw();
	glPushMatrix();
	glTranslated(TABLE_OX, TABLE_OY, 0.0);
	robot->Draw();
	if (showDebug)
	{
		opponent.DrawDebug();
	}
	glPopMatrix();

	DrawHud();
	if (pauseTimer > 0.0)
	{
		DrawMessage(message);
	}
	glPopMatrix();

	FsSwapBuffers();
}

// Shift from layout coordinates to the window:
void GameScreen::GetLayoutOffset(int& dx, int& dy) const
{
	const TableConfig& cfg = physics.GetConfig();
	int wid, hei;
	GetViewSize(wid, hei);

	int blockWid = (int)cfg.width + PANEL_GAP + PANEL_WID;
	int tableLeft = (wid - (int)cfg.width) / 2;
	if (tableLeft + blockWid > wid - SIDE_MARGIN)
	{
		tableLeft = wid - SIDE_MARGIN - blockWid;
	}
	if (tableLeft < SIDE_MARGIN)
	{
		tableLeft = SIDE_MARGIN;
	}

	int blockHei = ARM_OVERHANG + (int)cfg.height + BOTTOM_MARGIN;
	int tableTop = (hei - blockHei) / 2 + ARM_OVERHANG;
	int bottomAligned = hei - BOTTOM_MARGIN - (int)cfg.height;
	if (bottomAligned < tableTop)
	{
		tableTop = bottomAligned;
	}

	dx = tableLeft - (int)TABLE_OX;
	dy = tableTop - (int)TABLE_OY;
}

// Score and controls on a "jumbotron" panel to the right of the table
void GameScreen::DrawHud(void) const
{
	const TableConfig& cfg = physics.GetConfig();
	int x = (int)(TABLE_OX + cfg.width) + PANEL_GAP;
	int y = (int)TABLE_OY + 40;

	glColor3ub(70, 160, 255);
	DrawRoundedRect(x - 28, y - 62, x + 392, y + 246, true, 14);
	glColor3ub(16, 18, 26);
	DrawRoundedRect(x - 24, y - 58, x + 388, y + 242, true, 11);

	char str[128];
	snprintf(str, sizeof(str), "YOU %d", humanScore);
	int len = (int)strlen(str);
	glColor3ub(90, 150, 255);
	glRasterPos2i(x, y);
	YsGlDrawFontBitmap20x32(str);
	glColor3ub(255, 255, 255);
	glRasterPos2i(x + len * 20, y);
	YsGlDrawFontBitmap20x32("  -  ");
	snprintf(str, sizeof(str), "%d ROBOT", robotScore);
	glColor3ub(255, 90, 80);
	glRasterPos2i(x + (len + 5) * 20, y);
	YsGlDrawFontBitmap20x32(str);
	y += 50;

	glColor3ub(220, 225, 235);
	snprintf(str, sizeof(str), "%s - %s", TitleScreen::RobotName(robotChoice), TitleScreen::DifficultyName(difficulty));
	glRasterPos2i(x, y);
	YsGlDrawFontBitmap12x16(str);
	y += 48;

	char winLine[64];
	snprintf(winLine, sizeof(winLine), "First to %d wins", WIN_SCORE);
	char debugLine[64];
	snprintf(debugLine, sizeof(debugLine), "D: debug view (%s)", (showDebug ? "ON" : "OFF"));
	const char* lines[] = { "Mouse: move mallet", "R: re-serve puck", debugLine, "ESC: back to title", winLine };
	for (const char* line : lines)
	{
		glRasterPos2i(x, y);
		YsGlDrawFontBitmap12x16(line);
		y += 24;
	}

}

// White box with centered text over the middle of the table
void GameScreen::DrawMessage(const char* msg) const
{
	const TableConfig& cfg = physics.GetConfig();
	int cx = (int)(TABLE_OX + cfg.width / 2.0);
	int cy = (int)(TABLE_OY + cfg.height / 2.0);
	int textW = (int)strlen(msg) * 20;
	int halfW = textW / 2 + 30;

	glColor3ub(255, 255, 255);
	DrawRect(cx - halfW, cy - 40, cx + halfW, cy + 40, true);
	glColor3ub(0, 0, 0);
	DrawRect(cx - halfW, cy - 40, cx + halfW, cy + 40, false);
	glRasterPos2i(cx - textW / 2, cy + 16);
	YsGlDrawFontBitmap20x32(msg);
}


class MainProgram
{
public:
	enum
	{
		STATE_TITLE,
		STATE_GAME,
		STATE_QUIT
	};

	int state = STATE_TITLE;

	TitleScreen title;
	GameScreen game;

	bool Terminate(void) const;
	void RunOneStep(void);
	void Render(void) const;
};

bool MainProgram::Terminate(void) const
{
	return STATE_QUIT == state;
}

void MainProgram::RunOneStep(void)
{
	switch (state)
	{
	case STATE_TITLE:
		title.RunOneStep();
		if (TitleScreen::ENDSTATE_START_GAME == title.endState)
		{
			state = STATE_GAME;
			game.Initialize(title.robotChoice, title.difficulty);
		}
		else if (TitleScreen::ENDSTATE_QUIT == title.endState)
		{
			state = STATE_QUIT;
		}
		break;
	case STATE_GAME:
		game.RunOneStep();
		if (true == game.Terminate())
		{
			state = STATE_TITLE;
			title.Initialize();
		}
		break;
	}
}

void MainProgram::Render(void) const
{
	SetViewProjection();
	switch (state)
	{
	case STATE_TITLE:
		title.Render();
		break;
	case STATE_GAME:
		game.Render();
		break;
	}
}



int main(void)
{
	FsOpenWindowOption opt;
	opt.x0 = 0;
	opt.y0 = 0;
	opt.wid = WINDOW_WID;
	opt.hei = WINDOW_HEI;
	opt.windowTitle = "Air Hockey";
	opt.useDoubleBuffer = true;
	opt.sizeOpt = FsOpenWindowOption::FULLSCREEN;
	FsOpenWindow(opt);
	FsMakeFullScreen();
	InitSounds();                           // after the window exists

	MainProgram program;
	while (true != program.Terminate())
	{
		KeepSoundsPlaying();
		program.RunOneStep();
		program.Render();
		std::this_thread::sleep_for(std::chrono::milliseconds(10));
	}
	ShutdownSounds();
	return 0;
}