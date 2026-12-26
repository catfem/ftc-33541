# FTC 33541 passdown, 26 Dec 2026

What is on the robot, what is new and waiting, what to try first, what is open. Full detail:
[README-33541.md](README-33541.md) (controls, every tuning result, the simulators) and
[SHOOTER-MATH-33541.md](SHOOTER-MATH-33541.md) (the shooter's physics). The passdown of 21-22 Dec, with
the whole story of the odometry and the wobble: `git show e58f80b:PASSDOWN-33541.md`.

## Version Final 1 (26 Dec 2026): what the robot has now

**The code on the robot, on this PC and in the pull request "Version Final 1" is the same.** Installed 26 Dec 14:46 (`c1389a9`, md5 `fb7a0fb8`, the same file as on the PC). 412 tests, 0 failed. **This version hasn't been driven yet;** most of its parts were, in the builds of 26 Dec.

- **Gamepad 1 only drives:** sticks, RT = shoot (aims by itself, 1 to 4 balls), LT = load, LB = reverse. Everything else: gamepad 2. START on gamepad 2 exchanges the two.
- **Help for the driver:** soft walls, past the hive's legs, flat to a wall while loading, nose first. Off / on: gamepad 2, LT held + LB held 0.5 s (nose first: short press).
- **For the match:** a rumble with 30 s and with 10 s left, the hive's tips and the hit rate on the Driver Station.
- **What the robot learned can't get lost,** and an empty Pinpoint read at INIT no longer loses where Auto ended.
- **Try first:** Auto, then INIT TeleOp within a minute: place and alliance must be right before START. Then the drives in the next part. Then one Auto and one TeleOp on BLUE, which never ran on the real robot.

**The team decided (26 Dec), so don't "fix" these:** a turn by hand at a wall while loading doesn't stay, and the helps stay on with a doubtful position (both are features). Full stick at a wall pushes at ~63 % (ignore it).

**Not in it:** the builds of 26 Dec 12:01 to 14:28 (strict wall with a cushion, stronger leg help, no nose first). The team went back to 11:02. They are kept in the branch `backup/20261226-1428-strict-wall`, on this PC only.

**Still on the hub, not pulled, not looked at,** all of 26 Dec: 11:33-11:48 (`2b3ad6f`, this version without the last fix), 13:26-13:47 (`826babf`), 13:54-14:19 (`0df859b`), 14:29-14:37 (`fde6a04`).

## On the robot 26 Dec 11:25 to 13:25, and again since 14:46: soft walls, past the hive's legs, flat to the wall (26 Dec, 11:02)

- **Asked for by the team,** as help for the driver, not self-driving. **Installed 26 Dec 11:25** (`2b3ad6f`, md5 `d4384ce5`, the same file as on the PC). In the same build as the three parts below. README "Soft walls, past the hive's legs, flat to the wall". 411 tests, not tried on the robot.
- **What the driver notices:** full stick into a wall = it brakes just before and touches softly, then pushes. A corner that would catch the hive's leg slides past. While loading at a wall the robot turns flat to it by itself.
- **The right stick always wins.** Below half stick nothing is bent. Off / on: gamepad 2, LT held + LB held 0.5 s (both gamepads rumble).
- **Only when the robot knows where it is** (camera or Auto before). Otherwise it drives as before.
- **Try first, without balls:** half stick at a free wall, then full stick. Then slowly past a hive leg with a corner over it by ~2 in, then faster. Then load at a wall standing ~20 deg off.
- **Look for:** braking where no wall is (the position is off), pushing aside when you didn't want it, a turn that swings. Say which one, and pull the log: column `drive`.

## On the robot since 26 Dec 11:25: a rumble near the end, the hive's tips counted (26 Dec, 10:32)

- **In the same build as the two parts below.** README "A rumble near the end, the hive's tips counted". 400 tests, not tried on the robot.
- **Both gamepads rumble with 30 s left** (two long ones: the last round) **and with 10 s left** (quick, left-right: shoot and park). Counted from START, so press START when the match starts.
- **Driver Station line "Hive":** which cell is up, the tips, and how many of our balls go in, with its +-. The last run's result is on the screen before START.
- **It is an estimate, for our own practice.** The other robot's balls make it read too high. Nothing learns from it.
- **Try first:** TeleOp for 2 minutes with 3 or more tips. Count the tips and the balls that go in yourself, and compare.
- **A robot that drives itself to the shooting place is NOT wanted.** "Smart driving" means help for the driver's own driving: the part above.

## On the robot since 26 Dec 11:25: three bugs from the code review fixed (26 Dec, 09:58)

- **In the same build as "gamepad 1 only drives" below.** README "Three bugs from the code review fixed". 392 tests, not tried on the robot.
- **START right after INIT is fine again:** the camera code gets the start spot, and TeleOp finds out by itself that ours is the blue hive. INIT early is still better.
- **A Pinpoint that is silent at INIT is asked again once a second until START.** TeleOp shows "NO POSITION" after START? STOP, INIT again.
- **Gamepad 2: a right bumper pressed while a burst runs is for that burst,** also with 1 to 3 pollen. So report a burst before the next one shoots.
- **Try first:** INIT and START at once in front of our hive, drive, shoot: does the light go green soon? Then the same in front of the BLUE hive: does the robot aim at the blue hive without a click?

## What the runs of 26 Dec 01:31 to 08:29 show (written 26 Dec, 09:31)

- **33 logs pulled at 08:50** and deleted on the hub: 5 Autos, 9 TeleOps, the last three with the build of 08:06. README "What the runs of 01:31 to 08:29 show, and what could be better next".
- **No report on gamepad 2 in any of them.** The tips of the hive say that about 2 of 3 balls go in (58-69 %, an estimate).
- **With the build before 26 Dec 11:25, always: INIT, wait for "OK position (by the camera)", then START.** Pressed within 2 s, the start spot never reaches the camera code, and the first burst can be aimed from a place up to 6 in off (36 of 386 bursts since 24 Dec).
- **Three bugs found in the code review, fixed since (part above):** that one; a Pinpoint that is silent at INIT is never asked again (26 Dec 02:13: Auto shot 4 and stood still); an early right bumper on gamepad 2 after a burst of 1-3 balls reports the burst before.
- **Blue was never run on the real robot.** 103 of 103 runs were red. Do one Auto and one TeleOp on blue before the race.
- **Where the time goes:** 25.6 s per cycle, 63 % finding balls, 29 % bringing them back, 8 % shooting. A shorter burst wins little now. 1 s less per cycle or 3 % more hits: ~1.5 points per match each (estimate).

## On the robot since 26 Dec 11:25: gamepad 1 only drives, gamepad 2 can take over (26 Dec, 08:40)

- **Asked for by the team.** README "Gamepad 1 only drives, and gamepad 2 can take over".
- **Gamepad 1:** sticks, RT shoot, LT load, LB reverse. Nothing else.
- **START alone on gamepad 2:** it drives, gamepad 1 reports. START there again, or on gamepad 1: back. Every INIT begins with gamepad 1.
- **Everything else is on gamepad 2 with its LT held,** same buttons as before: LT + X = flowers, LT + A = shooter on, LT + B = off, LT + share = "forward here". Nose first: LT + LB.
- **Tell both drivers before the next match: the flowers are on gamepad 2 now, and it must be connected (START + B).**
- **386 tests, not tried on the robot.** Try first: robot on blocks, exchange and back while holding LT, RT and the sticks. Nothing may run by itself.
- **The buttons in the older parts below are the ones of their time.**

## On the robot 26 Dec 08:06 to 11:25, and still in the new build: the right trigger aims, faster loading loops

- **Installed 26 Dec 08:06** (`8728409`, md5 `45f4ce27`, the same file as on the PC). **Ran 08:08, 08:15 and 08:29** (10 min, no reports). The two parts below are in it too. The md5 changes with every build, because the SDK puts the build time in.
- **Asked for by the team:** "pretrain the walking shot model, make auto aim passive with RT, optimize the loop", "optimize the walking-shot speed". README "The right trigger aims too".
- **What the driver notices:** RT turns the robot to the hive while it spins up, standing too. The right stick takes it back. The right bumper is only needed to aim without shooting.
- **Walking-shot speed:** 16 in/s is already the best (simulated); nothing changed. The spin-up is what takes long. **Not built in, needs the team's yes:** a flywheel that keeps turning at 3000 rpm would save ~0.36 s per burst and cost battery.
- **Pretrained:** the learner for shots while driving believes a few reports less. Its start is still 0: only reports show what the real robot does differently.
- **Measured:** loops 16 instead of 25 ms while loading and driving. RT turned the robot from up to 83 deg off to 3 deg or less in all 14 bursts that fed. The 4th ball is out ~2.0 s after the press, as before.
- **Still to try:** RT with the back on the wall. If it swings or turns the wrong way: right stick, or let go.

## In the same build: nose first (26 Dec, 07:25)

- **Asked for by the team:** "any way to make chassis faster", then "yes, on by default". README "Nose first".
- **What the driver notices:** after ~0.5 s at full stick on a diagonal the robot turns its front or back the way it drives. The right stick stops it. **Off / on: START + dpad left on gamepad 1; in the build of 08:40 LT + LB on gamepad 2.**
- **Also new:** turning by hand while driving on a diagonal costs less speed and turns faster (the idle wheels do it).
- **Measured:** where it turned, 59 instead of 57 in/s after 1 s. Little, as simulated (~0.14 s on 96 in, nothing under 48 in).
- **Try it first:** free space, no balls, full stick at 45 deg for 1-2 s. Does it turn the short way and stop without swinging? Then full stick at 45 deg with the right stick. Too annoying? `NOSE_FIRST` = false.

## New buttons on gamepad 1: on the robot since 26 Dec 01:14 (first `018716d`)

- **Asked for by the team:** "Change the button RT to LT, and reverse to LB. RT to one-buttoned shooter, and allow to shot 1-4 ball." README "The shooter on one button".
- **RT (hold):** spins up, shoots the 1 to 4 balls that are in, goes off by itself. **LT (hold):** load. **LB (hold):** reverse. Slow drive is gone from TeleOp.
- **Try it first:** wheels free, hold LT and LB, look that both turn the right way. Then RT with 1, 2, 3 and 4 balls. Does it stop too early with a ball still inside? Then `SHOT_EMPTY_S` (0.7) up.
- **Tell every driver before the next match.** The old RT habit (load) now spins the shooter up and shoots. 26 Dec: 16 of 78 times it went on for a moment with nothing in.

## The hit rates in this project are too low, and nobody knows by how much (25 Dec, 21:20)

- **The team:** "some time the 4/4 is not recorded on gp2. a lot of time." Only 51 of 467 bursts have a complete report. README "Battery, and why the hit rates here are too low".
- **So "4 of 4 in 1 of 4 bursts" is the lowest it can be.** Were good bursts reported a fifth as often, it is 6 of 10. The best speed is the same either way.
- **25 Dec 23:23 to 00:37: 23 bursts, no report.** The one-press report was on the robot, but no press arrived: not pressed, or no gamepad 2 connected (START + B). README "The runs of 23:23 to 00:37".
- **What is needed most: one run in which EVERY burst gets its report,** 20 or more. All 4 in = only RB, with the new build. Without it nobody can say how far 95 % is.
- **Fixed, on the robot since 25 Dec 22:35:** a press right after the last pollen is kept for that burst. The one-press report built this afternoon would have given it to the burst before.
- **Battery:** full = a burst in 0.66 s, nearly empty = 1.38 s. No clear difference in the hits.

## The scatter (25 Dec, 18:15; read the part above first)

- **Asked for by the team:** "math algorithms to perfect the robot". README "What the math says about the misses".
- **199 reported pollen:** equal shots land as if their speed differed by 98 rpm, on a target of +-117. A perfect aim would get about 75 % per pollen, 4 of 4 in 3 of 10 bursts. The robot's aims now get about 70 %. **More code can win at most about 5 of 100 pollen; half the scatter would win 20.**
- **Nothing the robot measures explains the scatter.** Next step is not code: slow-motion video of 10 equal shots (angle, speed, slipping?).
- **Don't trust the older "95 %" numbers:** that simulator scattered 60 rpm. Use `-Dsigma=98 -Dlo=4180 -Dhi=4414`.
- **Changed, on the robot since 25 Dec 22:35:** closer in the target counts as wide as at the wall, and the 4 aims of a burst stay closer together. About 1 pollen of 100 more, simulated.

## On the robot since 25 Dec 22:35: consistent learning

- **Asked for by the team:** "make it consistent learning". README "Consistent learning".
- **Gamepad 2: all 4 in = only the right bumper,** one press. 53 of 496 bursts had a report until now. The screen says "Learned from 3 of 11 bursts". Report the misses too, or it never hears that it shoots too low.
- **What the shooter corrects by itself is saved** after every full burst and is there again after the power switch.
- **Its waits don't run after chance any more:** a third of the step, the full step when it is wrong again and again.
- **Simulated only, 359 tests.** Try first: shoot, press RB, look at "Learned from"; switch the robot off and on, and "AUTO ADJUST" should show the same numbers as before.

## On the robot since 25 Dec 22:35: what the robot learned can't get lost

- **Found in the code review of 25 Dec.** README "What the robot learns, and when".
- **Learned files:** switched off while it saved, or with a full storage, the robot could be left with an empty file, and then it had no scoring window. Now the old file stays until the new one is complete, and an empty one counts as none.
- **Auto Calibrate:** after its first SAVE every OpMode would have stopped at INIT with an error (a Java call the hub's Android 7 doesn't have). Fixed. **Don't press SAVE in Auto Calibrate before this build is on the robot.**
- **`pull-logs.ps1` copies the settings too** (`robot-logs\settings\<time>\`), only when something is new. On the hub it only reads them.
- **355 tests.** The script ran on the real hub 25 Dec 16:21 (47 settings files, 48 logs). The app was not on the robot yet. No motor does anything different.

## On the robot since 25 Dec 22:35: more tries at the flower in Auto

- **Asked for by the team:** "change the flower part". README "The flower in Auto: shorter pushes".
- **Why:** at 13:20 and 13:30 the flower gave 1 and 2 pollen in 4 s, always right after a new push began.
- **Now:** it pushes 0.3 s and lets go 0.25 s (0.5 and 0.25 before). "2 tips + park" stays there up to 8 s (4 before), with 4 in it leaves at once. It stops loading in time to shoot what is in.
- **Simulated only, 350 tests:** 3-4 pollen from the flower instead of 1-3, parked after 23-27 s, 28.7 s at the longest. The flower of the simulator comes from only 10 real pushes.
- **The runs of 15:29 and 15:31 fit it:** still with the old build the flower gave 4 and 4, each right after a new push, one every 1.9 pushes. README "What the runs of 15:23 to 16:19 show".
- **Try it first:** "2 tips + park" with a full battery. Count what comes out of the flower. Do the arms take the many short pushes? If they bend or rattle: less `PATH_PRESS_FLOWER_POWER` (0.4). Is it parked before 30 s?

## On the robot since 25 Dec 13:12: the light says when the battery is nearly empty

- **Installed 25 Dec 13:12** (`3f7184f`, md5 `b6c7ac91`, the same file as on the PC). Ran 13:20-13:36: two "2 tips + park", two TeleOps, no reports. README "What the runs of 13:20 and 13:30 show".
- **And 15:23-16:19:** 10 Autos, 3 longer TeleOps, no reports. **"2 tips + park" shot 11 and 10 pollen in 21 s, "Tip + garden + park" 6-7 in 13 s:** use the first. 39 TeleOp bursts, 4 came out in 37. README "What the runs of 15:23 to 16:19 show".
- **Open: Auto never got 4 in the garden** (14 tries, 3 at most), also touching both walls. Likely the side plate meets the corner pollen. The flower gave 1 and 2 in 4 s, always right after letting go and pushing again. So 3 and 5 of the 7 pollen for the second tip; ~8 s of the 30 were left.
  At the flower: changed, see above. The garden: open, have a look at the side plate.
- **Before Auto: INIT, then wait for "OK position (by the camera)", then START.** START came 0.5 s after INIT; at 13:20 the camera only answered at 10.3 s, at 13:30 the robot stood 4.5 in beside its spot.
- **Asked for by the team:** "its voltage too low, the battery signal rgb doesn't flash". README "The light says when the battery is nearly empty".
- **Now:** below 12.2 V at rest the light flashes red / orange for 1 s every 4 s, before START too, and the Driver Station says it. Before it only came at ~11.4 V. Replayed on 30 logs, 348 tests, not tried on the robot.
- **Check the Pinpoint's plug and cable at both ends.** On 25 Dec 12:50 it went silent in the middle of a burst and never came back; on 22 Dec its cable failed now and then. The hub's own log says its data line was stuck ("arb=true", every try until STOP; once before, 25 Dec 05:23): a loose or pinched cable, or the Pinpoint hung and needs its power off and on. It still fails for a moment now and then (3 times 13:20-13:36, back by itself). Without it: no position, no auto aim, no speed by distance (light yellow, blinking).
- **Next reports with a full battery:** one burst from 39 in, HIGH four times, made the robot aim 40-60 rpm lower from 32 to 40 in; the next three had 5 LOW. 3-4 reported bursts from there tell which is right.

- **Check the cable between the two hubs, and Expansion Hub 2's power plug.** It stopped answering for ~0.25 s 6 times in two days (hub log: 24 Dec 13:19, 21:53, 25 Dec 05:30, 06:59, 12:31, 16:11) and came back by itself. The whole loop stands still for that time. Not seen 13:20-13:36.

## Also in it since 25 Dec 13:12: Auto gets the corner pollen, and tries again

- **Asked for by the team:** "garden need just a little bit more push, and flower need to push harder", "auto doesn't really intake all the balls". README "Auto didn't get all the balls".
- **Why:** at the garden the last pollen lies in the corner, and the intake didn't reach that far. At the flower steady pushing got 1 in 4 s; the drivers let go in between.
- **Now:** push 0.6 at a wall and 0.4 at a flower (0.5 and 0.3 before). In the garden it drives in along the side wall and pushes to that side too (0.3), like the good run of 24 Dec 14:03. No new ball for 0.5 s: it lets go for 0.25 s and pushes again. The waits are the same.
- **Simulated only, 343 tests.** That the intake gets the corner pollen once the robot touches both walls is an assumption.
- **Try it first:** "Tip + garden + park" with 4 pollen in the garden. Does its right side touch the side wall? Are 4 in (purple light)? Do 4 come out? Then "2 tips + park": do the flower arms take 0.4? If they bend, less `PATH_PRESS_FLOWER_POWER`.

## Also in it (first installed 25 Dec 12:15): Auto pushes until it touches

- **It ran 25 Dec 12:16-12:23** (one full Auto, one TeleOp of 5 min, no reports): it touches and pushes at both places, the ghost ball is gone. Garden 3 of 4, flower 1.
- **And 12:29-12:50** (one Auto, one TeleOp of 20 min, 6 reports): 14 of 24 in, battery at 12.0 V at the end, Pinpoint silent for the last 26 s.
- **Asked for by the team:** "auto now goes too soft on some position, not achieving it". README "Auto stopped short of the wall: it pushes now".
- **Why:** the build of 11:36 knows its position 2-3 in better. The old one loaded well only because it ran into the wall by mistake. The new one stopped 1.4-2 in short of it, motors off: 0, 2 and 3 pollen at the garden, 1, 3 and 0 at the flower.
- **Now** it drives on until it touches and keeps pushing while it loads (power 0.5 at a wall, 0.3 at a flower, at most 4 in past the point). No auto gets slower.
- **Also fixed:** the 4th preloaded pollen was counted again after the first burst, in 9 of 9 Autos. "4 of 4" was 3, so it left too early.
- **The shots are not changed:** they left at the best speed the reports know. If they fall short on the field, it needs reports on gamepad 2.

## Also in it (first installed 25 Dec 11:36): more accurate Auto shots, and the 4th pollen stays in

- **It ran 25 Dec 11:42-11:49** (3 full Autos, 3 TeleOps, no reports): Auto stopped short of the wall and of the flower, see above.

- **Asked for by the team:** "The auto shot is not that accurate", and the 4th ball rolls out of the intake. README "Auto shots: the camera's right distance".
- **The camera's own error is 1.0 in, not the 3.5 in the robot had learned.** It thought it stood 2.5 in too near to the hive. The learning at INIT can't run away any more.
- **The reports of 25 Dec are kept,** at their right distances, in the code. New files: `33541_shooter_window_dec25b.txt`, `33541_shot_places_dec25b.txt`, `33541_camera_dec25.txt`. The old ones stay on the hub, unread.
  Nothing was lost: before the installation there was no new log on the hub, and its learning file was unchanged since 07:23.
- **START aims lower:** about 4280 rpm for all four (before 4275-4317, pollen 4 up to 4367). Pollen 2-4 should leave nearer to their aim, and the burst should be 0.05-0.14 s shorter.
- **A slow intake roll** (power 0.25) keeps the 4th pollen in while the robot brakes, backs up, turns or strafes, in TeleOp and Auto. If it gets out all the same, the count goes to 3.
- **Simulated, 336 tests.** The roll's power is a guess (`INTAKE_HOLD_POWER`, 0 = off).
- **Try it first:** INIT with the back flat on the wall. "Tip + garden + park" at full speed: does the 4th stay in? Then 5 bursts at the wall, **each reported on gamepad 2**.

## Also in it (first installed 25 Dec 09:13): the flower in Auto, arms first

- **Asked for by the team:** a distance, arms down, then in, get the balls, out, arms up. Before, the arms went down while the robot was already driving and turning in, and went up while they still touched the flower.
- **Now:** turn to the flower 23 in away with the arms going down, stop until they are down, straight in to 12 in, load, straight back out, arms up. In "2 tips + park", "3 tips" and every auto drawn on the page
  (the stop comes by itself, the page warns if there is no room). README "2 and 3 tips", "At a flower".
- **At every stop where it doesn't shoot, the robot now finishes its turn first.** Before, the real robot kept a heading that wasn't there yet; the simulator didn't show that.
- **Costs time:** "2 tips + park" 19-23 s (about 7 s left; since 25 Dec 14:00 the flower may use 4 s of it). **"3 tips" makes the third in time only on 1 of 6 simulated robots** (before 3 of 6): use "2 tips + park".
- **Simulated only, 330 tests.** Not timed: how long the arms need (`FLOWER_DOWN_S` = 1 s).
- **Try it first:** "2 tips + park" at half speed (Y), no balls, a hand on STOP. Look at the flower: are the arms down before it drives in, is it deep enough, do they clear it on the way up?

## Also in it (first installed 25 Dec 07:47): shots while driving learn for themselves

- **Why:** the version before (`64da183`) ran on 25 Dec 06:58-07:24, 62 bursts. 30 reported completely: all 4 in 8 of 30, pollen 84 of 120 (70 %, before 60 %), 28 LOW, 8 HIGH. Closer than 34 in: 0 of 6. The only
  reported burst while driving: 4 x LOW.
- **New:** reports of bursts shot while driving have their own learning (`DrivingSpeed`, file `33541_shot_driving.txt`); standing and driving can't spoil each other. The calculated part for driving counts from 2 in/s
  (before 6: the robot really drives only 5-7 in/s while it shoots). Undo takes it back too.
- **Voltage while driving is about 0.4 V lower** at the shooter; the pollen still leave at their aim, it only takes longer.
- **The supply stops earlier behind each pollen while driving** (`POLLEN_STOP_MARGIN_WALK_S` 0.035 -> 0.065, the team said yes). Fewer pollen should slip in too slow (3 of 8 bursts did), simulated all 4 in 85-87 -> 91-94 %, but 0.2 s
  longer per burst while driving. Standing bursts are the same.
- **Simulated only, 328 tests.** README "The long run of 25 Dec".
- **Try it first:** drive slowly across in front of the hive, hold the right trigger, 5-10 bursts, **each reported on gamepad 2**. Then a few driving at the hive and away from it.
- The tip autos below came with the same installation.

## Also in it (first installed 25 Dec 07:47): autos with 2 and 3 tips

- **33541 Auto has two more:** "2 tips + park" (48 points, 18-21 s) and "3 tips" (63 points, needs all 30 s). The flower steps are new (section above). Our robot alone, red and blue. README "2 and 3 tips".
- **Simulated only, 321 tests.** 2 tips: 6 of 6 simulated robots, about 9 s left. 3 tips: 3 of 6 make the third in time, and only if every shot of the preload and 7 of 8 after it go in.
- **The shots decide:** tip 1 needs all 4 preloaded in, the reported bursts of 25 Dec did that 3 times of 10.
- **New for every auto:** it leaves a loading place as soon as the color sensor has counted 4, the intake runs on while driving if it has fewer, and it should start ~0.5 s sooner
  (the shooter's tables are read at INIT, not after START).
- **Never tried:** loading at a flower in Auto, picking up the pollen that fell out of the hive.
- **Try it first:** "2 tips + park" at half speed (Y), no balls, a hand on STOP. Then "Tip + garden + park" at full speed (it uses the new loading too), then 2 tips with pollen.
- Merged into `master` and `team33541-auto-calibration` (`07dcbe7`), on top of the version before (section below).

## Before it (25 Dec 06:56, still in it), ran 06:58-07:24: shots off the wall, shooting while driving

- **Why:** the version below ran on 25 Dec 05:17-05:30 (21 full bursts, 12.2-12.75 V). 10 reported: all 4 in 3 of 10, pollen 24 of 40, 11 LOW, 5 HIGH. Off the wall it overshot, while driving it was wild.
- **Off the wall:** the speed table assumed a 68 degree launch, the reports fit about 71. At 28 in it now shoots about 4180 rpm instead of 4620, at 36 in 4100 instead of 4230. The wall's speed stays the learned one.
- **LOW can mean too fast** (top edge, drops in front): the learning now knows. The team can help: such a pollen is HIGH on gamepad 2.
- **Driving is slow while pollen are left** (trigger held, shooter on): 16 in/s, 12 on a weak battery (`SHOT_WALK_MAX_IPS`, `SHOT_WALK_MAX_WEAK_IPS`, 0 = off). Asked for by the team. Simulated all 4 in: 12.0 V 66 -> 89 %, 13.2 V 73 -> 96 %, bursts 0.2-0.3 s shorter.
- **The learning was kept** (both files on the hub, last report 05:29). The new version goes on with them.
- **A report can't move another distance more than its own** (it did: 36 in moved 28 in by -540 rpm, now -98). The wall is only taught from about 42-52 in.
- **Simulated and fitted only, 318 tests.** README "The first runs of it".
- **Try it first:** full battery (13.5 V or more at rest). 5 bursts at the wall, 5 at about 36 in, 5 at about 28 in, standing, **each reported**. Then slowly across while shooting.
- **Known, not changed:** back flat on the wall the position reads about 2 in too close to the hive. The learned part takes that up.

## Before it (25 Dec 04:58, still in it): 4 of 4 more often

- **Simulated, all 4 in, build before (`8da4dca`) -> now:** 12.0 V 36 -> 84 %, 12.2 V 53 -> 90, 12.4 V 62 -> 92, 12.8 V 78 -> 97, 13.2 V 80 -> 96, 13.6 V 78 -> 98, 13.9 V 47 -> 97 %.
  A burst standing takes 0.03-0.13 s longer from 12.8 V up (0.3 s at 12.4 V, 0.6 s at 12.0 V); while driving it is 0.15 s shorter. Table and reasons: README "4 of 4 more often".
- **Not shown on the robot.** Its first ten reported bursts: all 4 in 3 of 10. Before it: 12 of 49 bursts, 44 of them from 19 Dec, before the new grip. If equal shots still land that differently, no speed control gives 95 %.
- **First of all now:** charged battery (13.5 V or more at rest), robot at the wall, 5-10 bursts, **each reported on gamepad 2**. That shows the real rate, and the aims follow it.
- **It starts from other aims:** about 4340 / 4376 / 4355 / 4440 rpm, from the old reports with corrected speeds, in a new file (`dec25`). If it shoots worse than before: `SHOT_WINDOW_BUILD = "dec19b"`
  brings the robot's old reports back (their speeds are up to 40 rpm too high).
- **In it too:** a jitter counted as a pollen is taken back; a full-battery report no longer lowers the aims twice; the supply can't hold a pollen for good while driving. 311 tests.
- **Faster on a good battery:** from 12.8 V at rest a burst may give up 2 % of its best chance for time (`BURST_GIVE_UP`), 0.02-0.06 s from 13 V up. 5 % cost hits after learning.
- **Lowest battery for about 95 %:** 12.4 V at rest, about 20-25 % left (rough: one real 25 minute run, 24 Dec 21:35, 13.80 -> 11.45 V). The light only says "charge" at about 11.4 V.
- **Reviewed (25 Dec):** the whole robot code; no important issues found.
- **Simulator settings that match the 24 Dec logs:** `-Dloop=0.007 -Dmnoise=28 -Dline=0.072,0.082,0.072,0.064 -Dg19s=0.015`.
- **Still weak:** below 12.4 V at rest, and pollen 4 above all. That is the motor's top speed: charge, or less drag (does the flywheel rub?).

## The builds of 24 and 25 Dec in one minute

- **What is on the robot now: see the top.** On 25 Dec: commit `c7c31fc` (branch `team33541-auto-calibration`), installed 25 Dec 09:13 (hub and laptop file identical, md5 1bac8801), ran one TeleOp 09:14 and one Auto 09:16. The learned files stayed as they were. Before it: `4c4bcd8` (07:47, md5 41eab271): one Auto 07:56, one TeleOp 08:00-08:02. All these logs were pulled, read and deleted on the hub (25 Dec 09:25). Before it: `64da183`, installed 25 Dec 06:56 (hub and laptop file identical, md5 9b014a5d), two TeleOp runs 06:58-07:24, logs pulled and deleted on the hub. Pushed with `07dcbe7`. The learned files stayed as they were. Before it: `22970db` (04:58, md5 359e6321), ran 25 Dec 05:17-05:30. Before it: `8da4dca` (24 Dec 18:44, md5 1a59ce12), `89e6866` (18:16, never run), `d8c2ccc` (15:48), which was `8720289` (15:04) with both flower arms down at 0.66; `4eaafb4` (15:44, one TeleOp run) had them at 0.63.
- **`limelight` is in the robot configuration since 24 Dec 15:22, and the camera works.** Logs of 24 Dec 14:00-15:49 pulled and read (README "The first real runs with it"):
  - **The battery was never charged:** 13.46 V at 14:09, 11.3 V at 15:49, 7.8 V under load. That is why the shots were slow. Charge it before judging the new shooter.
  - Two runs started with a **wrong INIT spot** (15:08, 15:48). With the camera: stand still for 2-3 s in front of the hive after START, it puts the robot right.
  - Nobody reported a burst, so how many went in is not known.
- **On the robot since 25 Dec 04:58, not tried on a full battery yet: no more overshoot there** (24 Dec night), README "No more overshoot on a full battery". It is part of the same new build as the section above (APK md5 359e6321).
  - Logs of 24 Dec 17:50-22:28 (first charged battery, 73 bursts): the flywheel shot 60-80 rpm over its aim from 12.2 V up and swung by ~170 rpm while it waited.
  - Two causes: full power until the 30 ms old reading was there (`SHOOTER_SEE_NOW`), and a battery value that followed the flywheel's own push (`BATTERY_SAG_S`, `BATTERY_BACK_S`).
  - The high-battery rule is 50 instead of 180 rpm per volt. Reasoned, not measured. Simulated all 4 in: 73 -> 73 % at 13.6 V, 51 -> 68 % at 13.9 V, but 4-5 points worse at 13.5 V.
  - **Try it first:** a full battery (13.5 V or more at rest), robot at the wall, 5 bursts, each reported on gamepad 2. Only reports can say if the aims are right up there.
- **New in `8da4dca` (24 Dec evening), ran on the robot 24 Dec 19:32-22:28**, 299 tests, README "Pollen 2 is let through, and the light knows the battery":
  - Pollen 2 was stopped for ~60 ms for nothing in 11 of 12 bursts: `POLLEN_TRAVEL_S` {0.068, 0.090, 0.067, 0.072}. Simulated 0.03-0.04 s shorter bursts, as many in.
  - The light no longer flickers red in a burst. It judges the battery without the motors' dips, also with the shooter off, and **now says red at the wall below ~11.4 V at rest**.
- **Also new in it, seen working in the log of 21:35:** with an empty battery (below ~11.4 V at rest) the light flashes red / orange instead of solid red (team, 24 Dec evening). 301 tests. README "The RGB light".
- **On the robot since 24 Dec 15:04, first runs that afternoon.** 296 tests, all simulators, and the real TeleOp, Auto and Computer Drive on a fake robot:
  - **Shooter:** no more false supply stops before a pollen (false touches 3.8 -> 0.6 in a real burst, replayed; pollen 2 had a second cause, see above). README "No false stops". The rest of the slow shots is the battery and a flywheel that got ~2.5 % heavier to turn: **charge, and check if it rubs.**
  - **Auto aim** looks straight at the hive and aims ahead only while the trigger is held: smoother driving. README "Auto aim".
  - **The light is green only if the math and the camera agree.** Without `limelight` in the robot configuration it is yellow at best. Blinking yellow = no position. README "The RGB light".
  - **Flipped tags** (FRC's swinging camera pose): the hive tag that doesn't fit the others is left out, and the camera needs 2 s to overrule the start spot. Simulated worst case standing: 20 in -> 3 in. README "The flip". Auto says "THE CAMERA sees it at ..." only after those 2 s of INIT.
  - **Weight:** 11.35 kg in all simulators; the gains were searched again and stay.
  - **Review fixes:** INIT no longer uses the last run's start spot; the wall button counts more than a camera that was knocked; Pit Check isn't READY with skipped steps; Computer Drive uses the page's INIT spot.
  - **The whole code on one map:** `CODE-MAP-33541.md`, or open `tools/codemap/code-map.html`.
  - **Try it first:** a full battery, robot at the wall, 5 bursts, each reported. Then auto aim on and drive slowly around the hive.
- **Also new in it, not tried yet: the camera is trusted for the starting point** (README "Limelight: the hive's tags"). A sure camera says where the robot starts, in TeleOp and Auto; when it isn't
  sure, it isn't used and the pods go on alone. The heading stays the gyro's. Its own error is kept in `33541_camera_dec25.txt`. Tested on the PC only: 285 tests, and the real TeleOp and Auto with a fake Limelight.
  - It needs `limelight` in the robot configuration (there since 24 Dec 15:22).
  - **Try it first:** INIT TeleOp flat on the wall, facing the hive with its cell up: "x 64" or "x -64" and "reads about +2.4 in". STOP, pull the robot 3 in off the wall, INIT again: it must say about
    x 61 (or -61) and "The camera moved the start: about 3 in". Then cover the camera: "no hive tags", and the position must stay.
  - The auto now drives to its path from where the camera sees the robot: first time at half speed.
- **Before it:** commit `d8a8cdc` (everything below), installed 24 Dec 13:16 over `3f23cd5`.
- **Installed 24 Dec 13:16, not tried on the robot yet:** 33541: Computer Drive, driving from the web page's Drive tab (README "Drive from a computer"). **Home only:** the rules forbid it at an event (R704, R901),
  so it is an OpMode of its own and TeleOp / Auto don't know it. Tested on the PC only: 275 tests, and the real OpMode + page with a simulated robot, also with hanging Wi-Fi.
  - **Try it first:** wheels off the floor, 30 %, one person at STOP: W, then let go; W, then switch the computer's Wi-Fi off: do the wheels stop within half a second? Then on the floor.
  - The robot's Wi-Fi still has the default password: change it on the Manage page, else anybody near can open the page (driving needs the PIN).
- **Before it:** commit `3f23cd5` (everything below, with Auto Calibrate and Pit Check), installed 24 Dec 12:47. TeleOp ran with it on 24 Dec 13:14:48 to 13:15:29, the first run of anything newer than
  `0168938` (log read: README "No false stops"). The Limelight is plugged in and answers (172.29.0.1), but
  the robot configuration `33541` had no `limelight` until 24 Dec 15:22: without it the camera is not used **and does not rest between OpModes, so it stays hot.**
- **Installed 24 Dec, not tried yet:** 33541: Auto Calibrate (README "Auto Calibrate"). The robot measures odometry, gyro,
  its size, flywheel and supply timing by itself and guides a person through the rest. Tested on the PC only: 263 tests, and the whole OpMode once with simulated hardware.
  - The forward pod counts backward again (step 2 below), so the odometry part should run through. If it still stops with "forward pod ...", the pod is bad again.
  - **Try it first:** back flat on a wall, 6 ft free in front, 3 ft to each side, no balls, one person with a finger ready to let the trigger go. It turns LEFT first. Compare before -> now
    before pressing Y. LB + B puts the old numbers back.
  - Without a saved calibration everything runs with the same numbers as before; INIT only reads one more small file.
- **Installed 24 Dec, not tried yet:** 33541: Pit Check; on the laptop: the match replay (README "Pit Check", "Replay a match"). Tested on the PC only: 241 tests, and
  the replay with all 441 real logs. The drive, the shooter and the auto are as in `39b9ae5`; TeleOp and Auto only write 7 more values in their log.
  - **Try it first:** robot on a cart, no balls in it, run Pit Check once all the way. Is every step's text right, does each wheel turn forward first? Write down the amps of the 4 wheels:
    there are no numbers for them yet, and LB is the one we doubt.
  - It checks what we know is weak: the forward pod (it was blind backward on 22 Dec), LB, the battery under load, the flywheel's cable (22 Dec 19:09: 9 times full power, 0 rpm).
- **Before it:** commit `39b9ae5`, installed 23 Dec 23:53, never driven.
- **Installed 23 Dec 23:53, not tried with the real camera yet: it rests between OpModes** (README "It rests between OpModes"). Tested with a fake Limelight only. The camera also
  needs metal between it and its PLA mount: it was over 80 C on 23 Dec.
- **Before it:** commit `0168938`, installed 23 Dec 19:36 (hub and laptop file identical), used 19:39-20:10: 25 bursts, log read. **The new shooter works:** pollen 3 and 4 come
  0.18 s sooner each and leave at their speed (before 13-59 rpm too slow), 1.14 s from trigger to pollen 4. Only one report on gamepad 2 so far.
- **Installed 23 Dec 23:19, not driven yet: shots from the side, away from the wall and while driving; learning only from full bursts; undo.** README "Shots from the side". Only simulated.
  - A gamepad 2 report from anywhere now moves the speed for that place by as much as it is worth. Before, only all LOW or all HIGH did anything there.
  - Fewer than 4 pollen counted or reported: nothing is learned, nothing adjusted. The Driver Station says "NOT learned: not a full burst".
  - Gamepad 2 share / back = undo: all back to before the last reported burst, again = one further back.
  - **Shooting while driving:** right trigger held + left stick: the robot turns to the hive by itself, aims beside it for the pollen's drift (no fault), and each pollen waits until
    it is aimed. Right stick = you turn, until the trigger is let go. Standing bursts are exactly as before. Simulated: 3.3 of 4 in (before 0.3), best slowly across or away,
    bad when driving at the hive. README "Shooting while driving". It needs the right position: INIT at the wrong spot turns it to the wrong place.
  - The new file on the hub is `33541_shot_places.txt` (`..._dec25b.txt` since 25 Dec, 10:00); the old `33541_shot_distance.txt` is no longer read.
  - **Try it first:** 3 bursts of 4 from one place at the side with auto aim on, each reported; then undo once and look at the line it writes. Then hold the trigger while driving across, stick at 0.3, then 0.5. Room around the robot: it turns by itself.
- **Installed 23 Dec 23:19, not driven yet: what that log showed.** README "The evening log of 23 Dec" and "Walls".
  - The hive cell follows the robot. 10 of 23 bursts were shot from the other half with the wrong cell picked. **With auto aim on, driving over the middle turns the robot round.**
  - Auto: the hold pushed the robot ~60 in away while it shot, because one odd read had turned the sideways speed round. Now that is checked all the time.
  - The supply's own start is no longer counted as pollen 1.
  - Walls: the pods count 144-149 in from wall to wall instead of 141, that is learned in every run; a flower is no longer taken for a wall; a good pod is no longer called blind after two pushes.
    After a long drive a robot in the field is not taken for a wall (at most 8 in off), and a pod that goes blind now and then is found at once again.
  - Only simulated. **Try it first:** the auto at half speed; then drive to the far side: the light and "speed by distance" must be for the far cell without a click.
- **Before it:** `c3c0402`, everything of 23 Dec below, installed 23 Dec 15:45. New in it and **only simulated so far:** the wobble cures, auto adjust, the intake push and pollen 1's timing.
  It has run since (19 bursts, 15:46-16:04, log read): **the intake push works, 17 of 18 full bursts had all 4 out.** But the bursts got slow and their timing wrong, see the next line.
  Before it: `9354d5e` (13:56), `139cc8e` (13:49), `94754af` (13:37), the team's own build of 23 Dec 13:06, and `d4e08f2` of 22 Dec 22:03.
- **On the robot since 19:36: the whole opening counts, and the burst waits less.** The push pulls the battery down ~0.4 V more, so the supply started slower than
  the code thought: a useless stop in nearly every burst. Now the feed counts travel instead of time, every pollen has a speed window, the window knows the hive's real shape
  and the bounces, and pollen 4 is not aimed higher for nothing. Simulated: 4 of 4 +6 to +17 points at every battery level, 0.1 s shorter around 12 V, the same time on a full one. README "The whole opening counts".
  **Try it first:** 10 bursts of 4 at the wall, reported on gamepad 2 (the last reports are from 21 Dec, before the new grip layer), then pull the log.
- **In the same build: the code review's 14 fixes, and no mark mode any more.** What you notice:
  - The shooting area is always the calculated one. Gamepad 2 START does nothing now, left stick click = the other cell.
  - Assigning a gamepad (START + A / B) no longer starts the shooter or marks a pollen.
  - B in a burst also stops the feed, until the trigger is let go.
  - Gamepad 1 dpad up / down now really changes the shots (before only the number on the screen).
  - The flywheel stays at pollen 4's speed while the trigger is held (before it ran up to 5000).
  - Reports from the side at the wall's distance are learned; reports without a known place, or shot with the wall's speed from elsewhere, are not
    ("NOT learned" on the screen). The learning no longer holds up the driving.
  - Hardware Check turns the wheels the same way as TeleOp. **Look at one wheel once:** it should turn forward.
  - Motor Test "PLAIN POWER" is real plain power, "SAVED" is only shown when the file was written, the Shooter Test uses its own log.
  Simulated: bursts the same as before (13 V: 79-81% 4 of 4 in both, 5400 bursts each), all autos 132 of 132 bursts, 2.30 s.
  From 50 in at 35 deg with the table 150 rpm too low: 7 -> 93% 4 of 4 after 12 reported bursts (before it learned nothing there).
- **INIT at the robot's start spot (back to the wall, straight at the hive), or press gamepad 1 START.** In 9 of those 19 bursts the robot thought it stood somewhere else and
  changed the speed by up to 294 rpm. It now ignores places from where nothing goes in, but not every wrong spot.
- **New, try it:** two cures for the wobble at a standstill. The slow one (push, jerk, push): the turn motors rest once it stands.
  The fast one (5 swings a second, fresh battery): `TURN_KP` 0.18 -> 0.10. README "Resting" and "Fast swing".
- **New, try it: auto adjust.** The shooter measures how much speed a pollen takes, how strong the flywheel is and which
  pollen leave too slow, and corrects its timing in the next pollen or burst. Simulated 4 of 4: strong grip 33-80 -> 94%, a flywheel 5% weak 47 -> 93%,
  normal the same. Off: `AUTO_ADJUST = false`. README "Auto adjust".
  **Try it first with 5 bursts at the wall:** the Driver Station line "AUTO ADJUST" should show a push of 95-105% and waits under 120 rpm.
- **New, try it: intake push.** In a burst the intake runs with the supply for 0.35 s at 70%, to push the last pollen from between
  the two into the line, and again at full power if it still hangs. Simulated 4 of 4 with a last pollen that often hangs: ~52 -> 86%; with
  none hanging it costs 3-6 points (battery). Off: `INTAKE_PUSH_S = 0`. README "Intake push". **Try it first:** 5 bursts of 4 at the wall. Does the 4th come up
  every time, and do pollen 2 and 3 still land? If they come too close together, lower `INTAKE_PUSH_POWER`.
  If the 4th comes up every time, try `INTAKE_PUSH_POWER = 0.5`: simulated 1-4 points better.
- **New, try it: no useless supply stop before the first shot.** The robot expected pollen 1 after 0.03 s, since the gate moved it takes ~0.11 s or more.
  Simulated bursts ~0.1 s shorter, 4 of 4 the same. README "When pollen 1 comes". If the gate moves again, measure `POLLEN_TRAVEL_S[0]` again.
- **New grip layer on the flywheel (team, 23 Dec):** nothing changed in the code, the team says it shoots well after a few bursts. The robot did not
  learn that by itself (it only learns from gamepad 2 reports, there were none). Logs: at 13:53 the battery was at 11.5-10.9 V, so it aimed at
  4060-4250 rpm, ~590 ms between pollen; at 14:03 with a fresh battery 4310-4330 rpm, ~210 ms. The team: it got good a few
  bursts after the battery change, so most likely the layer wore in: pollen 1 took 343-471 rpm in the first 4 bursts of that run, 300-386 in the 11 after.
  One early burst was also shot during the fast swing (3 deg). **After a new layer: shoot ~5 bursts before judging or reporting on gamepad 2.** In 6 of 14 loads of 4 only 3 were counted going out: the team says the last one sits between intake and supply (intake push, above).
- **New in it, not tried on the robot yet:** the closed gate holds with power again, and one ball with a dip in it is not counted twice (3 balls, 4 shown).
- **The color sensor was turned another way** (team, 23 Dec ~13:46). Checked with a log of 4 loads: the limits stay. That log showed one more
  mistake, fixed and installed 13:56, not tried yet: the 4th ball spat out was sometimes not counted, so the next 3 showed 4.
- **Tested on the PC only** (178 unit tests, all simulators) except where a line says otherwise. The team has run OpModes with builds of
  23 Dec (hub logs of 12:31 to 14:09, read: the wobble, the balls, the bursts).
- **Backup from before it:** git tag `robot-before-goal-22dec`, and the folder
  `StudioProjects/ftc33541-backups/20261222_before_goal_auto_ui`.
- **Pushed only as a backup:** `backup/20261223-1013` on GitHub, up to `94754af`. The branch `team33541-odometry-sideways` itself is only on this laptop.

## New on 23 Dec (on the robot since 13:37, last install 13:56)

| What | In short | README |
|---|---|---|
| **33541 Auto** | One autonomous: 5 ready-made autos and your own from the web page. Loads, waits, lowers the arms, shoots, parks, keeps the time; TeleOp goes on from where it ended. Replaces "Drive Path" and "Shoot Preload" | "Auto" |
| **Web page** | New: draw and pick autos, live field, both hives the right way round | "Live field view" |
| **RGB light** | Purple = 4 of 4 balls, purple / green = and shoot from here, blue = wait for the flywheel, orange = supply stuck, red flashing = the opponent's nectar is in, white = ball counted; green = shoot, red = not from here; yellow: see the top | "The RGB light" |
| **Full** | A ball that stays at the color sensor while the intake pulls = 4 of 4, whatever was counted. Never 5 any more: that was the 4th one shaking, seen as new balls (light flashing red) | "Color sensor" |
| **Gate** | `ballin` opens to 0.23 (team) and is not powered once it is open. Closed it holds with power again: without, the balls pushed it open (tried 23 Dec 13:40) | top of the README |
| **4 of 4 more often** | The supply stops ahead of the next pollen; the shortest burst that keeps 4 of 4. Simulated: 80 -> 93% at 13.2 V, 72 -> 87% at 12.4 V, 0.03-0.12 s longer | "Stop ahead and aims for time" |
| **Loop time** | The Pinpoint is read in its own thread. Expected 12-18 ms, was 20-28 | "Loop time" |
| **Strafing** | The stick snaps to straight within 8 deg, the turn is countered before it starts: ~4-5% further | "Full speed sideways" |
| **Battery** | A starting wheel gets 8 V for the first 0.1 s: same distance, the battery drops to 9.7 instead of 8.6 V | "Battery use" |
| **Hold** | Position hold 0.25 / 0.042, tuned for 12 kg and still the best at 11.35; turning and path gains were already at their best | "Tuning for the 12 kg robot" |
| **Pollen counter** | Works at the real loop time: 4 counted in 29 of 32 real bursts (before 8) | "The pollen counter" |
| **Shooter Bot hidden** | "33541: Shooter Bot" is off the Driver Station: it would drive the new gate arm far past its range at START | below |

The robot as a 3D model with moving parts (private, from the CAD of 22 Dec): https://claude.ai/artifact/2vHMTpyd9dtJX9t5DAMGG2
Since 23 Dec it shows the **proposed new shooter** ("New shooter in the 3D model" below), which is **not on the robot**. The robot as it is, with belts and chains: version history, "Current robot with belts, chains".

## What to do next, in order

1. **Look at the left back wheel (LB), wheels off the floor.** The logs say it most likely pushes 12-20% less than the others:
   the robot turns when it strafes, and a little when it drives straight. Does it turn by hand as freely as the
   others, are the rollers clean, is it tight on its shaft, does it spin as fast in 33541: Hardware Check? Then swap
   its motor cable with RB's: if the robot now turns the other way, it is the motor or the cable. Fixed: ~9% faster sideways, and `DRIVE_YAW_FF = 0`.
2. **Measure the odometry again: 33541: Auto Calibrate** (or 33541 Odometry Setup). The forward pod was blind backward on 22 Dec from 10:33 to 11:56, but **it counts both ways again
   since 22 Dec 12:46** (logs until 23 Dec 20:10, straight driving: 66-73 in/s at full stick forward, 60-73 backward; found only on 24 Dec, this page said "broken" until then).
   Nobody told us what was changed, so look at its spring and screws once. **But the last setup we have a copy of (22 Dec 11:57) was measured while it was blind:** forward pod
   1.3 mm left of the middle, before that 28 mm, CAD 26 mm. If nobody ran it since, the position is up to ~2 in off after turning.
3. **Try the version on the robot** in this order:
   1. TeleOp, no balls: does it drive as always? Read the loop time on the Driver Station (12-18 ms expected).
   2. **33541: RGB Test:** are the colors the right ones?
   3. One burst of 4 at the wall: "Last burst" shows 4 speeds. Then 5-10 bursts, reported on gamepad 2.
   4. Bump the robot standing still, from every side: it comes back and stops.
   5. **33541 Auto** with "Tip + leave" at half speed (Y), free space, no balls, a hand on STOP. Then full speed, then with 4 pollen.
      "Tip + garden + park" last: where the pollen lie in the garden is a guess from the manual's drawing.
4. **Look at the open gate: does its arm press on the shooter's left side plate?** In the new CAD it opens upward and touches that plate at about
   55 deg; 0.23 (team, 23 Dec) would be 62 deg (if servo 0 is the CAD's closed position and the servo turns 270 deg). Shooter on: if the arm touches or the servo hums in the first 0.6 s, set
   `BALLIN_OPEN` to 0.20 (54 deg: just free of the plate, ~6 mm beside a pollen in the middle). **Do not go above 0.25.** Not changed: the team decides.
   **The closed gate** (it holds with power again): shooter off, load 4 and keep the trigger held at purple. It must stay closed.
5. **Measure with a tape:** the field wall to wall (**141 or ~147 in? The pods say 147**); the robot from its turning point to its front, back, left and right
   (`FIELD_SIZE_IN`, `ROBOT_*_IN`, then `ROBOT_SIZE_UNSURE_IN = 0`). Auto Calibrate measures the robot by itself, it only needs its width.
6. **Battery and wiring:** 0.166 ohm, a good one has ~0.08. Plugs, fuse, main switch, an older battery. That is ~0.4 V more
   when driving and ~0.6 V more when shooting, worth more than any code.

**Before every match:** 33541: Pit Check, and flower arms UP at the start. With the arms down the robot is 20.8 in long, the start limit is 18 (R102).

## The robot

| Part | Name in the config | Notes |
|---|---|---|
| Drive | `LF` `RF` `LB` `RB` | goBILDA 435 rpm, 104 mm mecanum, brake on release, no drive encoders used (`RUN_WITHOUT_ENCODER`) |
| Intake, supply, shooter | `intake` `supply` `shooter` | flywheel 1:1 (10T:10T chain), 1 motor |
| Ball gate | servo `ballin` | closed `BALLIN_BRAKE` 0 at init and with the shooter off (-0.03 was tried and taken back 22 Dec); open `BALLIN_OPEN` 0.23 with the shooter on (team, 23 Dec; 0.2, 0.23, 0.25 on 22 Dec; flipped 22 Dec evening; before: 0.2 closed / 0 open). No power once it is open; closed it holds (23 Dec, `BALLIN_HOLD`) |
| Odometry | `pinpoint` (goBILDA Pinpoint, Control Hub I2C bus 1) | 2 pods; the heading is the Pinpoint's own gyro (the navX code was removed 20 Dec) |
| Light | servo `rgb` (goBILDA RGB Indicator Light) | one color per state (README "The RGB light"); missing = just no light |
| Flowers | servos `flower1` `flower2` | mirrored: opposite ways. Up (0) at START and then not held; gamepad 2 LT + X = down 0.66 for both (`FLOWER_1_DOWN`, `FLOWER_2_DOWN`; the same since the servo was fixed, 24 Dec), held, and back up. Model control on/off moved from X to gamepad 2 both triggers |
| Color sensor | `color` (REV Color Sensor V3, Control Hub I2C 0) | at the intake: counts the balls in and out, one that stays there = full, 4 of 4 (23 Dec); in TeleOp it only watches. `subsystems/BallSensor`, `BallCounter` |

- There's no `imu` in the config, and the code doesn't need one. The Control Hub's built-in
  BHI260AP answers on I2C bus 0, but nothing uses it.
- Limelight 3A, mounted 23 Dec (upside down, lens up and forward over the intake), its page set and checked. The code finds the robot's place
  on the field with the tags under the hive's raised cell (README "Limelight: the hive's tags"). It is `limelight` in the robot configuration
  since 24 Dec 15:22, on the Control Hub's blue USB port, and it works.
- Battery plus wiring: 0.166 Ω, measured from the logs (a healthy one is ~0.08).

## OpModes

| OpMode | What it does |
|---|---|
| **33541 TeleOp** | Driving (field-centric, heading hold, counter hit), intake / supply / shooter, bursts, reports, auto aim, light |
| **33541 Auto** | The autonomous: which auto, red / blue, start delay and half speed are chosen after INIT with a gamepad |
| **33541 Odometry Setup** | Hold A: the robot drives itself to measure the pods. Again after every change to the pods or the drive motors' plugs |
| **33541 Shooter Test + Log** / **33541 Calibrate from latest log** | Step test, then the flywheel model from its log (START applies, STOP cancels) |
| **33541: Pit Check** | Before every match: every part once, PASS / FAIL (installed 24 Dec, not tried yet) |
| **33541: Auto Calibrate** | After every change to the mech, the pods or the motors: back flat on a wall, hold the right trigger, Y saves (installed 24 Dec, not tried yet) |
| **33541: Computer Drive** | Home only: the web page drives the robot, with a PIN (installed 24 Dec 13:16, not tried yet) |
| **33541: Hardware Check** | One wheel at a time, shooter encoder |
| **33541: RGB Test** / **33541: Color Sensor Test** / **Motor Test** | One part at a time |
| ~~33541: Shooter Bot~~ | Hidden since 23 Dec (`@Disabled`). At START it sends `ballin` to the far end of its travel; today's gate arm only has room from 0 to ~0.2-0.25. TeleOp does everything it did. **The team decides if it is deleted** (with `BotShooter`, `BallServos`, `Feeder`; Hardware Check needs `BotShooter`) |

Controls: README "Controls (TeleOp)". Gamepad 1 drives and shoots, gamepad 2 reports bursts, picks the target and has everything else (LT held). START on gamepad 2 exchanges the two.

## Shooter: what we know

- **Settings:** A 5000 / Y 4200 rpm; per-pollen burst; scoring window `dec25b`; trims 0. A follows the distance to the hive cell (gamepad 2 LT + START = off).
- **Real robot, 19 Dec: 2.94 of 4 in per burst.** Then the shooter's screws were tightened (only 2 had been tight) and random landings
  stopped. The new burst has only been simulated.
- **Fastest gains now, no code:** a full battery (12.6 instead of 11.8 V: 0.5 s per burst; on 23 Dec afternoon it was at 11.5-12.2 V), and a few reported bursts with
  pollen 1's trim 25-75 rpm higher: if they go in, the robot learns that pollen 1 may leave faster.
- **2 and 2 doesn't work** (2.1-2.6 in per burst against 3.2). Nothing in the code does it.
- **No code gets to 100%.** What is left is how much two equal shots differ, and pollen that slip past the standing supply: that is the mech plan.

## Mech plan for 4 of 4 (in this order)

1. **Find what causes the landing scatter (no parts needed).** From one marked spot, with the
   flywheel fully back to speed each time, shoot the same pollen 10 times, then 10 different
   pollen. Mark where each lands.
   - Same pollen tight, different pollen spread: **the pollen differ.** Measure and sort them,
     or go to step 2.
   - Same pollen spread too: **it's the shooter.** Check hood flex, the dot anti-slip fabric
     (dots or gaps), and pollen entering off centre.
2. **Squeeze every pollen the same way.**
   - 0.1–0.2 in of compression is ±33% around 0.15 in.
   - Use a rigid hood at one compression, or a spring-loaded (floating) hood that presses with
     the same force whatever the pollen's size.
   - Add side guides that centre the pollen, and one even grip layer.
   - **Target: ±1.5 in landing spread** (±60–80 rpm).
3. **Hold the next pollen at the same spot every time.** Put a stop just before the flywheel and
   open it one pollen at a time. **Target: ±5 ms.** `ballin` may already be that stop.
4. **Then add a second flywheel motor and a heavier flywheel.**
   - 2× inertia ≈ 75 g of steel ring at 35 mm radius; 5× ≈ 300 g.
   - It spins up from rest that much slower, so keep it spinning during a match.

Shooter sim of 21 Dec, with the burst code of then (no random landings, 6 seeds × 80 bursts, 13.45 V unless
noted); the order of the rows still holds:

| Change | IN per burst | All 4 | Pollen 1 → 4 |
|---|---|---|---|
| 21 Dec robot (per pollen) | 3.13 | 35% | 758 ms (12.6 V: 1154 ms) |
| Steps 2 + 3 (scatter ±60, steady feed) | 3.90 | 91% | 791 ms |
| Steps 2–4 (+ 2 motors, 2× flywheel), 12.6 V | 3.98 | 98% | 822 ms |
| Nonstop, 5× flywheel + 2 motors, scatter ±60, steady feed | 3.81 | 82% | 221 ms |
| **Nonstop, 5× flywheel + 2 motors, scatter ±30, steady feed** | **4.00** | **100%** | **220 ms** |

### New shooter in the 3D model (proposal of 23 Dec: nothing built, no strength test)

| Build order | Parts | Meant to | Code |
|---|---|---|---|
| 1 | Hood bar + sprung pad (2 springs, 2 mm of travel, ~23 to 35 N), fits the old exit bar's holes. **Print files: [mech/hood-and-guides](mech/hood-and-guides/README.md)** | press every pollen the same (step 2); check the spring force first: press one pollen 4 mm down on a kitchen scale, 2.4-3.6 kg fits | new scoring window |
| 1 | Pollen guides, 3 pieces, ~1.2 mm of play per side, same folder. Fit today's gate arm (~2.2 mm beside it) and today's left plate with 3 new 4.2 mm holes, at (y, z) = (-5.97, 241.64), (-5.97, 251.64), (31.03, 251.64) mm in the CAD | bring pollen in on the middle (step 2) | none |
| 2 | Stop arm on the `ballin` servo's hub | hold the next pollen ~9 mm before the flywheel (step 3) | **gate values first, see below** |
| 3, only for nonstop | Second flywheel motor (last motor port), 2 sprockets 10T, 22-link chain, 141.6 mm hex shaft, longer left side plate, chain cover, roller guard | get speed back faster (step 4) | new motor name, turns the opposite way (seen from its own shaft end) |
| 3, only for nonstop | Steel roller 50 mm, ~0.9 kg, ~4.6x inertia, turned and **balanced**; dot anti-slip fabric goes on it again | lose less speed per pollen (step 4) | new Shooter Test, hit detection, see below |

- **Stop arm: set `BALLIN_OPEN` to ~0.055 before it is powered.** 0.25 drives it into the left side plate. It has room only from ~13.5 deg (a pollen
  just passes) to ~17 deg (touches the plate): 0.050 to 0.060 on a 270 deg servo. Creep up by hand first. Never use 0.055 with today's arm.
- **Print before you buy:** the guides and the hood need no new motor and no lathe. Per pollen, a heavier roller only adds time (README): it pays off only nonstop.
- **The steel roller stores ~46-50 J at 4500 rpm and runs on long after power off:** hands away until it stands still. The first flywheel chain (robot's right) has no cover.

**Code work that comes with each mech change** (not started):
- **New flywheel motor or mass:**
  - Run Shooter Test + Log, which fits a new model.
  - Divide the hit thresholds (`SHOT_ON_RPM`, `SHOT_OFF_RPM`, `SHOT_MIN_FALL_RPM`,
    `SHOT_TOUCH_*`) by the inertia factor. **With the 4.6x roller that is most likely not enough:** one pollen
    would take ~74 rpm (43-102) instead of ~340, and the hub reads in steps of 43 rpm. Plan a sensor at the shooter entry.
- **Nonstop with a heavy flywheel:** the rpm dips run together, so hits can't be counted from
  rpm. It needs a sensor at the shooter entry (the `color` sensor is a candidate: ask first).
- **New hood or squeeze:** a fresh scoring window, learned from gamepad 2 reports.

## Drive: how it works now

- **Field-centric** on the Pinpoint's gyro. Gamepad 2 with LT held: back = "forward here", dpad left = field-centric on / off.
- **Heading hold:** right stick let go: it brakes the turn, then holds the heading (`control/TurnLoop`: it controls the turning speed the gyro reports).
  Swinging fast: lower `TURN_PER_RAD` (8.5 -> 7); `TURN_KP` is at 0.10 already (0.18 until 23 Dec).
- **Counter hit** (dpad right on / off): only standing with the sticks let go; it goes back to its spot, measured with the pods' own
  counts. **Driving is the driver's:** any stick turns it off.
- **Pin guard (G421):** pressing on a robot that doesn't move, it lets go in time. Simulated: never longer than 3 s, no false let-go in 216 runs.
- **Position:** pods + prediction from the motors where a pod is off the floor + walls. Gamepad 2 LT and left stick held down 0.5 s = "standing flat against a wall now".
- **Caps:** a reversing wheel stays under its stall current, a starting one gets 8 V for 0.1 s. Neither costs distance.

## Open items

- Everything under "What to do next".
- **The supply jams while intaking** with 2 pollen in (log 22 Dec: full power, 0 rpm). The team fixes it mechanically.
- **The Pinpoint's I2C cable failed now and then on 22 Dec**, and Expansion Hub 2 stopped answering once (11:18): check the cable between the hubs.
- **Color sensor:** 4 of 4 pollen counted right, one at a time. Still to try: 4 in one go and FULL (purple about 0.5 s after the 4th stops), nectar, spitting out. It only watches; ask the team before it moves anything (idea: stop the intake at 4).
- **Flowers sink when up?** Then `FLOWER_HOLD_UP = true`.
- **Not approved, do not build:** the web page off by default, the gate at START, a time limit on the counter hit.

## Team rules for the code

- **Where the pollen land is learned only from gamepad 2 reports** (or a calibration the team runs on purpose). What the robot can
  measure itself, the flywheel's speed, it corrects on its own since 23 Dec (team: "auto adjust parameters when its loss too much or
  didn't reach the speed it want"). Manual trims are fine.
- **Never make a movement slower to fix something.** If a fix can't be done otherwise, say so.
- **Driving is the driver's:** no hold pulls the robot back while a stick is used.
- **Install only when no OpMode is running.** No `-Force` without asking.
- **Never ask `hardwareMap` for a name that isn't in the config.** Optional devices use `tryGet`.
- **Commit on a branch, not on `master`.** Push only when asked. Never merge a PR unless asked.
- **The 3 review fixes (`3824e09`) stay.**
- **Our mech is our own** (not team 16010's). Only 16010's shooting method was tried as a
  strategy.

## How to

- **Build and install:** in PowerShell, from the project folder, run `.\install-robot.ps1`.
  - It builds offline and refuses while an OpMode is running (it watches the log grow).
  - It installs over adb and restarts the Robot Controller app.
  - If a streamed install fails with no reason, `adb install -r -t --no-streaming <apk>`
    worked on 21 Dec.
- **Build only:** `gradlew.bat :TeamCode:assembleDebug`. Gradle needs a short temp folder on
  this laptop; the script sets `-Djava.io.tmpdir=%USERPROFILE%\gt`.
- **Unit tests:** `TeamCode/src/test` (JUnit 4.13.2).
- **Logs on the hub:**
  - `/sdcard/FIRST/data/33541_shooter_<time>.csv` has one row per loop: t, stage, power, volts,
    rpm, target, feeding, burst, hits, …, x, y, heading, drive.
  - `33541_pollen_<time>.csv` has one row per pollen.
  - The hub has no clock battery, so file times can be off.
  - **Copy them here and free the hub:** `.\pull-logs.ps1` (to `robot-logs\<day>\`; deletes on the hub only what was copied and
    checked; `-CopyOnly` deletes nothing). It also copies the settings to `robot-logs\settings\<time>\` when something in them is new.
- **Replay a match:** open `tools/replay/replay33541.html` in a browser, then the day's folder in `robot-logs`.
- **Read the logs:** `tools/burst_log.py`. Watch live: `tools/live_watch.py`.
- **Settings on the hub** (`/sdcard/FIRST/settings/`):
  - `33541_shooter_pidf.txt`: model, gains, speeds, trims
  - `33541_shooter_window_dec25b.txt`: gamepad 2 reports from the wall
  - `33541_shot_places_dec25b.txt`: gamepad 2 reports from everywhere else
  - `33541_shot_driving.txt`: gamepad 2 reports of bursts shot while driving (new: there after the first such report)
  - `33541_odometry.txt`: the setup (must say `setup=pinpoint3`)
  - `33541_camera_dec25.txt`: the camera's own error, learned at the wall
  - `33541_autos.txt`: your own autos from the web page, and which one is chosen
- **Sims:**
  - Autos: `TeamCode/src/test/.../control/PathSim` (README "Simulated driving")
  - Shooter (runs the robot's own code): `sh tools/physim/run.sh learn 80 101 13.45 ...`. See
    README "21 Dec: 2/2, where the misses come from".
  - Drive (`tools/physim/drivesim2d.py`):
    - none: before/after
    - `check`: all robots + guard
    - `real`: the robot's own loop
    - `pins`: pin guard
    - `backwards`: odometry flipped
    - `strafe`: full stick sideways
    - `aim`, `hold`: auto aim, counter hit
    - `tune`: gain search
  - Browser sims: `tools/physim/gamesim2d.html` (a full BioBuzz match) and
    `tools/physim/drivesim2d.html` (counter hit and pin guard). Private online copies:
    - game sim: https://claude.ai/artifact/NPPJnvJzE77AQZSC7P2LB2
    - drive sim: https://claude.ai/artifact/YGS1q1fEQM275NcTtWFWL9
- **The hub:** Control Hub `33541-RC`, Driver Station `33541-DS`. Web page (home only):
  `http://192.168.43.1:8080/33541`.
