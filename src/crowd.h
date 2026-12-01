#ifndef CROWD_H_IS_INCLUDED
#define CROWD_H_IS_INCLUDED

#include <vector>

#include "shared.h"

class Crowd
{
public:
	enum Team
	{
		TEAM_HUMAN,
		TEAM_ROBOT
	};

	void Layout(int screenWid, int screenHei, int tableLeft, int tableTop, int tableWid, int tableHei);
	void Reset(void);
	void Update(double dt, double puckY, double tableHei);
	void OnGoal(PhysicsEvent ev, bool gameOver);
	void Draw(void) const;

private:
	struct Fan
	{
		double x, y, scale, dim;
		Team team;
		unsigned char skin[3], shirt[3], hair[3];
		bool hasHair, hasSign;
		double phase, freq;
	};

	struct Strip
	{
		double x1, y1, x2, y2, dim;
		bool bench;
	};

	struct Flash
	{
		double x, y, life;
	};

	std::vector<Fan> fans;
	std::vector<Strip> strips;
	std::vector<Flash> flashes;

	int layoutKey[6] = {0, 0, 0, 0, 0, 0};
	unsigned int rng = 12345;
	double time = 0.0;
	double cheer[2] = {0.0, 0.0};
	double sad[2] = {0.0, 0.0};
	double tension = 0.0;
	bool holdMood = false;

	double Uniform01(void);
	void BuildStand(double x1, double x2, double y1, double y2, bool frontOnRight, double humanShare);
	void DrawFan(const Fan &fan) const;
};

#endif
