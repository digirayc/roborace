# Roborace: one open brain, many different cars

Project whitepaper, version 2.0 · 1 January 2027

## The idea

**Roborace is an open racing series in which every car is driven by the same AI.** Nobody brings a secret driver. What differs is the car, and the life each copy of the AI has lived in it.

Three words carry the whole project:

- **The brain** is the shared driving software. It is open source, everyone develops it together, and installing it is your ticket to the grid.
- **The pilot** is one copy of the brain plus its own memory. It starts out like every other pilot and becomes its own character, race by race.
- **The car** is the pilot’s body. Teams design it, and this is where they can surprise everyone.

![Diagram. One shared brain, the same release for everyone, becomes three pilots, each with its own memory and its own car. They race, every pilot for itself. The public race logs feed each pilot's own memory and help everyone improve the brain.](docs/whitepaper/brain-pilots-cars.png)

*How the brain, the pilots and the cars fit together*

Most autonomous racing works the other way round: identical cars, and each team writes its own software. We share the driver and let the cars differ.

### What is new in version 2.0

- A step-by-step explanation of how the brain sees, remembers, decides and learns.
- The results of our first experiments, including the one that went badly.
- One changed decision. The first brain will no longer be told exactly where everything is. It gets only what a camera on its own car could have seen.
- The exam an upgrade has to pass, with the pass marks written down in advance.
- The main engineering choices, and the reasons behind them.

### Where things stand

The project is young. No race software has been released yet. This table shows how far each part has come, so that nobody mistakes a plan for a result.

| Part of the idea | Where it stands today |
| --- | --- |
| Rules of the contest and of ownership | Decided |
| Limited view plus memory for the driver | Tried in a small simulation: it helps |
| One brain for different cars | Tried in a small simulation: good with normal grip, poor in a slippery car |
| A replay that matches to the last bit | Tried on a small model: it works. Real ARM hardware is still to come |
| Racing wheel to wheel | Not tried yet |
| Driving from real camera images | Not tried yet, planned for phase 2 |
| A real car | Not tried yet, planned for phase 2 |
| Whether people enjoy watching | Not tried yet, and the question that matters most |

## Why now

Racing cars without drivers is not a new idea, and we do not know who had it first. An earlier project, also called Roborace, built remarkable cars, but the company behind it is gone now.

When we shared our proposal, someone who had worked there until 2017 [answered in public](https://github.com/roborace/roborace/pull/1). Roborace was an attempt to build a show, he wrote, and in his view it never became fun to watch. We took that as our first lesson.

Our starting point was an [anonymous forum post](https://bitcointalk.org/index.php?topic=5496589) from May 2024. It imagines one open driving algorithm that a worldwide community builds together and nobody owns, with races and championships around it. It holds many more ideas than we could use here, and we recommend it as a source of inspiration. Not everything in it is part of this project.

Three things make this the right moment.

**One AI can now drive many machines.** Sony AI’s [SPARC](https://arxiv.org/abs/2511.09737) took about 100 cars it had never seen around a track in Gran Turismo 7, working out each car from how it responded. [AnyCar](https://arxiv.org/abs/2409.15783), from Carnegie Mellon, controls different small real cars with a single model. [RAPTOR](https://arxiv.org/abs/2509.11481) flies ten different real drones, from 32 grams to 2.4 kilograms, with one tiny network of 2,084 numbers.

**AI can now race, not just drive.** [GT Sophy](https://doi.org/10.1038/s41586-021-04357-7) beat top human players in Gran Turismo. In 2026, researchers in Zurich ran [real drone races](https://arxiv.org/abs/2605.22748) with up to four AI-flown drones on track at once.

**AI can now race by sight.** [MonoRace](https://arxiv.org/abs/2601.15222), a drone with one ordinary camera and a motion sensor, won a 2025 competition in Abu Dhabi and beat three human world champions on the way.

We have not found anyone who has put these together: different real cars, one shared open driver, wheel to wheel. That is the space Roborace wants to fill.

## One brain, many lives

What makes a person unique? Suppose, for a moment, that intelligence is the same everywhere. Then what sets us apart is the body it lives in, the circumstances it meets and the life it has lived. That thought sits at the heart of Roborace.

Whether it is true of people is a question for philosophy. For machines, it can be tested, and the evidence is encouraging.

**Bodies matter.** [LocoFormer](https://arxiv.org/abs/2509.23745) is one neural network that drives many kinds of walking and rolling robots. Within seconds, without any change to the network, its inner state settles into a pattern that belongs to the body it is in.

**Experience matters.** The same network fell over on its first try with a robot that had no ankle motors. It kept that failure in memory and walked by the third try.

**Chance matters too.** According to PubMed, [genetically identical fish](https://doi.org/10.1038/s41467-022-34113-y) raised in identical tanks already behaved differently on their first day. Over ten weeks, the differences grew.

We built a small model to see how these pieces fit together. Every virtual pilot used the same learning rule and remembered which overtaking moves had worked.

![Line chart. How recognisable a pilot is by its choice of moves after a season: 0.44 with different cars and memory kept, 0.15 with identical cars and several equally good moves, 0.01 with identical cars and one clearly best move, 0 with different cars and memory erased every race.](docs/whitepaper/pilot-character.png)

*Our own simplified model, December 2026: 4,000 virtual pilots, one learning rule, six possible moves*

The lesson is simple. Wipe the memory after every race and no character appears, even in different cars. Keep the memory but make the cars identical, and the pilots tend to drift towards the same best answer. **Character grows out of a body and a past.**

This is a model, not a measurement of real cars. It tells us what to build and test first.

## How the brain works

**Fifty times a second, the brain turns what it sees, what it remembers and what it knows about its car into a decision: where to steer, and how hard to speed up or brake.** Everything else in this chapter explains that sentence.

![Diagram. Three things go into the brain: the car it is in, what it remembers and what it sees now. The brain is the same in every car. Out comes the decision: where to steer and how hard to speed up or brake. The car moves and the brain looks again, 50 times a second.](docs/whitepaper/one-decision.png)

*One decision of the brain, repeated every 20 milliseconds*

The car it is in · size, weight, power, tyres left\
What it remembers · the last seconds, its past races\
What it sees now · track and rivals, slightly late\
The brain · the same in every car\
The decision · where to steer · how hard to speed up or brake\
the car moves, and the brain looks again: 50 times a second

The brain is a neural network. You can picture it as a long chain of very simple sums, whose numbers have been tuned by practice. It is not a book of rules. Nobody writes “brake 30 metres before the corner” or “overtake on the inside”. It is not a chatbot either: it does one thing, and it does it quickly.

This chapter describes the design we are building towards. The next ones explain how it is trained and how much of it we have tested.

### What it sees

The brain gets only what its own car could know.

| What goes in | For example | What it does not get |
| --- | --- | --- |
| The track ahead | Where the edges are, how the road bends | What lies beyond the next crest or behind another car |
| Rivals in view | Where they are, how fast the gap closes | Rivals it cannot see, and what any rival is planning |
| Its own movement | Speed, rotation, its last commands | A perfect position from above |
| Its own car | Size, weight, drive, energy and tyres left | The exact grip under its wheels |

What it sees is also slightly late and slightly wrong, as it would be with a real camera. In our experiment, the view arrived 60 milliseconds late. That sounds like nothing. At 10 metres per second, a 1:10 scale car has travelled 60 centimetres by then, about its own length.

The first version receives this view as numbers. The second version has to work the same things out from camera pictures. Because the numbers are already limited in the same way, we expect the step to pictures to be smaller. Whether it is, we still have to show.

### What it remembers

A pilot has two memories, and they do different jobs.

|  | Working memory | Career memory |
| --- | --- | --- |
| How far back it goes | The last few seconds | Every official race so far |
| What it is for | Driving right now | Becoming someone |
| When it changes | At every decision | After a race |
| Who can check it | Anyone, by replaying the race | Anyone, by rebuilding it from the public logs |

**Working memory** is a small note the brain writes to itself and rewrites at every decision. It lets the brain do things that a single glance cannot:

- **Feel the grip.** I steered this much and the car turned that much, so the road must be slippery.
- **Allow for the delay.** What I see is a moment old, and I know what I have done since.
- **Keep a hidden rival in mind.** The blue car went behind the red one. It has not vanished.

**Career memory** is what turns a copy into a character. Its rules are fixed: it comes only from public logs, it never rewrites the brain itself, and the same logs always give the same memory. How best to turn a pile of old races into useful habits is still an open question, and one of the most interesting in the project.

### One decision, step by step

This example is an illustration, not a recording.

1. **Look.** A corner is coming, the car ahead is close, and the gap is shrinking.
2. **Compare.** A moment ago the gap was bigger. The rival brakes earlier than I do.
3. **Feel the car.** In the last corner, the front slid wide. There is less grip than usual.
4. **Weigh it up.** Attack now, or wait for the straight? No line of code answers that. In training, choices that tended to end in a better finish became stronger, and the others faded.
5. **Act.** Steer a little to the inside, and brake slightly later than last time.
6. **Remember.** Update the note, then look again. At 10 metres per second, the car has moved 20 centimetres since step 1.

The brain does not say these sentences to itself. Inside, there are only numbers. Showing viewers in plain words what those numbers mean is a task of its own.

### Why the same brain does not always do the same thing

Give the same brain the same view, the same memory and the same car, and it makes exactly the same decision, every time. That is what makes a race repeatable.

On track, those three things are almost never the same. One pilot sees an open road and another sees a rear bumper. One car has fresh tyres, the other has saved energy. One pilot lost out at this corner last month. The brain is shared, but the situation never is.

### When it cannot see

Cameras get blinded by low sun, dirt and darkness. So the brain in a real car will also report how well it can see. If it cannot see well enough, the car stops safely. Behind that sits an emergency stop that does not depend on the brain at all.

## How the brain learns

At first the brain knows nothing. It steers at random and crashes at once. Then it tries again, millions of times, in simulation. Whatever led to a better result becomes a little more likely, and whatever led to a crash becomes a little less likely. Engineers call this reinforcement learning. Most of us call it practice.

Four ideas shape that practice.

**The coach sees everything, the driver does not.** During training, a second network looks at the whole track, every car and the exact grip, and tells the driver whether its situation is getting better or worse. The driver itself never sees any of that. It learns from a well-informed coach, yet it learns to cope without one. Sony AI trained a [camera-based Gran Turismo driver](https://arxiv.org/abs/2504.09021) the same way.

![Diagram. Simulated races, with a different car every time, give the driver only a limited, late and noisy view, and give the coach everything, exactly. The coach sends the driver praise or criticism. The coach is used only in training.](docs/whitepaper/training.png)

*How the driver is trained*

Simulated races · a different car every time\
The driver: this becomes the brain · learns to cope with what it can see\
The coach: used only in training · judges how good each situation is\
steering and speed\
a limited, late, noisy view\
everything, exactly\
praise or criticism\
On race day the coach stays at home. The driver has to manage with its own eyes and memory.

**Every lesson is in a different car.** Grip, steering, power and balance change from one practice run to the next, and nobody tells the driver what has changed. It cannot learn one car by heart. It has to learn how to get to know a car.

**The goal is to win, not to look tidy.** In a [2025 study with real drones](https://arxiv.org/abs/2512.11781), the pilots were rewarded only for winning. They learned to overtake and to block without being told how. They also flew better than pilots trained to follow an ideal line.

**Opponents must vary.** A brain that only ever races its own copy gets used to its own habits. Ours will train against older versions of itself, a simple rule-based driver and cars of many kinds.

Public race logs feed this process too. A crash, a missed chance or a strange duel can become a practice exercise for the next release. Every race makes the next brain a little wiser, whoever won it.

### How much practice does it take?

Less computing than we feared, at least for a small first step. In our experiment, a driver made 38 million decisions in training. At 50 decisions a second, that is almost nine days of driving without a break. On one core of an ordinary processor, without a graphics card, it took about three minutes.

A brain that races others, and later one that reads camera pictures, will need far more. We will measure the cost on the real race core before we spend money on it.

## What we have tested so far

These are small experiments on a simplified car, made to settle design questions before the real work starts. They have not been reviewed by anyone outside the project. We share the numbers so that you can argue with them.

### Does the brain need a memory, and honest eyes?

We trained small drivers to steer cars they had never met around tracks they had never seen. Some had a perfect view in training. Others had to make do with a view like a camera’s: 60 milliseconds late and a little wrong. Half of each group had a working memory. Then all of them were tested with the camera-like view.

![Dot chart. Average share of drives finished without leaving the track, tested with a camera-like view: 42% trained with a perfect view and memory, 47% trained with a camera-like view without memory, 47% trained with a perfect view without memory, 73% trained with a camera-like view and memory.](docs/whitepaper/view-and-memory.png)

*Our own experiment, January 2027. Each dot is one training run, tested on 2,000 new pairs of car and track for 10 seconds each. The line marks the average*

Drives finished without leaving the track, all tested with the camera-like view\
average

Two lessons follow. First, a driver spoiled by a perfect view in training struggles when the view gets worse. Second, memory helps, but only if the driver has learned to use it under real conditions. When we wiped the working memory at every step, nearly every drive ended off the track.

This is why we changed the plan. **The first brain will have limited eyes and a working memory from day one.**

With a much worse view, 100 milliseconds late and twice as noisy, memory still looked useful on average: 53% against 42%. But the runs varied too much to be sure.

### Can one brain really handle different cars?

Only partly, so far. We took the four drivers of the best kind, those trained with a camera-like view and a memory, and put them in three cars that differed in nothing but grip.

| The car | Drives finished, average of four drivers | From worst to best driver |
| --- | --- | --- |
| Good grip | 95% | 88% to 100% |
| Medium grip | 84% | 75% to 96% |
| Slippery | 21% | 7% to 52% |

The drivers did slow down in the slippery car, but not enough. The most careful of the four did best. Such a slippery car was within what they had practised, so this is a real weakness and not a trick question.

It is also the most useful result we have. It tells us where to push: more practice at the edges, a bigger network, practice laps before the race, and limits on how extreme a car may be.

### Is a good result just luck?

Sometimes. We trained each kind of driver four times, changing nothing but the random starting point. With a perfect view and a memory, the four drivers finished 76%, 72%, 64% and 12% of their drives under the conditions they had trained in. One lucky run proves nothing. So every upgrade will have to show all of its training runs, not just the best one.

### Does a replay really give the same race?

Computers of different makes can round numbers differently. After 20 simulated seconds, the same small program gave positions that differed by a few trillionths of a millimetre between an Intel-type processor and an ARM one. That sounds harmless, but in a race with contact, tiny differences can grow until another car wins.

The cure is a set of strict building rules and our own copy of the mathematics library. With both in place, eight differently built versions of the program agreed on every last bit. A trained driver, run in five different builds over 300 drives, also made identical decisions. The ARM results come from an emulator, so real ARM hardware still has to confirm them.

### What these tests do not show

There was one car on the track, with no rivals and no overtaking. The view was made of numbers, not pictures. The physics was simple, the networks were tiny and hardly tuned. None of this proves that the racing will be good. It tells us which way to build.

## On race day

Every car runs the same official release of the brain, frozen before the event and checked at the start. Each pilot is on its own. It has no link to the others, does not know they share its brain, and learns about its rivals only by meeting them on track. Its goal is to finish ahead of them, not to set a pretty lap time.

Nobody steers from the pit wall. The pilot decides when to attack, when to defend and when to spare the tyres. A team that wants its car to behave differently has two honest options: change the car, or improve the brain for everyone.

### A pilot that outlives its car

When a team builds a new car, its pilot moves into it, memory and all. Think of a human driver changing machines: the experience stays, the body has to be learned again.

This gives fans something that robots rarely offer, a career to follow. The pilot that lost a championship on the last lap is still the same pilot next year, in a better car.

To keep it fair, a pilot’s memory is built only from its official races, and those logs are public. Anyone can rebuild the memory from the logs and check that nobody has edited it. When a new brain is released, each pilot relives its own history with it, so that its character carries over. How well that works is one of the things we have to test.

### Two ways to win

|  | The race | The upgrade |
| --- | --- | --- |
| Who takes part | Teams with a car | Anyone with an idea for a better brain |
| What is the same for all | The brain release | The test cars and tracks |
| What wins | Finishing first | Beating the current brain |
| Where it counts | Team championship | Authors’ championship |

The second contest matters because every improvement also helps your rivals. People who give their best ideas away deserve a podium of their own.

## What makes it worth watching

A race needs two things: battles on track and someone to cheer for. We treat them as separate problems, because solving one does not solve the other.

### Battles

Wanting to win is not enough. In the 2026 drone races, the aircraft had identical hardware and flew close to the perfect line, and successful overtakes were rare. In Gran Turismo, two versions of GT Sophy passed each other often, mostly by slipstreaming on the straights. The chance to pass has to come from somewhere.

Our own model points the same way. Different cars give pilots different characters, but on their own they add very few overtakes. The track and the rules do most of the work.

![Bar chart. Simulated scenarios out of 200 that gave a good race: starting rules 49, cars balanced by race results 69, stronger boost 93, easier passing on a wider track 119, wider track and boost 151, track, boost and balancing 189.](docs/whitepaper/good-racing.png)

*Our own simplified model: three different cars, 20 laps, no slipstream. A good race has at least 3 overtakes on average and no car winning more than 60% of the time*

So we plan to test three rules early:

- Every track has at least two real places to pass.
- Every car gets the same limited reserve of extra power to spend during a race.
- Cars are balanced by how they race against each other, not by lap time alone.

The last rule matters more here than in other series. In Formula One, [a study of 65 seasons](https://doi.org/10.1515/jqas-2015-0050) found that the team counts for more than the driver. Our driver is the same for everyone, so without limits on the cars, the richest team would simply win.

### Someone to cheer for

People do watch AI compete. On [Saltybet](https://doi.org/10.1177/15554120241238262), a long-running channel where computer characters fight each other, viewers invent personalities for the fighters. The audience is loyal but small, usually a few hundred people. In a [2025 YouGov survey](https://yougov.com/en-us/articles/52918-will-robots-make-their-way-into-sports), one in three US sports fans showed some interest in a robot-only league, and 40% in humans competing against robots.

That is curiosity, not yet a fan base. Here is how we hope to earn one:

- **Pilots with a past.** Names, rivalries, bad days and comebacks, all of them real and on the record.
- **An open mind on screen.** Because the brain is open, we can show what a pilot is planning: “saving tyres, attacking in two corners”.
- **Human against AI,** as exhibition races alongside the championship.

One thing we will not do is hand out random bonuses to spice things up. That makes a lottery, not a sport.

### Our own pass marks

It is easy to call a race exciting after the fact. So we set the bar before the first race is run. Before any league starts, 30 test races with three different cars have to show:

- at least three overtakes per race on average, counted only if the position is kept until the next timing line and was not won through a crash or a penalty
- no car winning more than 60% of the races
- at least 90% of the cars reaching the finish
- at least half of 30 viewers from outside the project wanting to see the next race, and able to say who they were rooting for

These numbers are a first estimate. We may change them before the test races, in public and with a reason, but not afterwards. If the races fail, we change the cars, the tracks or the format first. The league waits.

## How the brain gets better

The track decides, not a vote. Anyone can propose an upgrade, and everyone’s upgrade sits the same exam.

![Diagram. The path of an upgrade: idea, locked in, exam, rebuilt in the project code, release. An upgrade that does not pass goes back to the idea stage, with its results public.](docs/whitepaper/upgrade-path.png)

*The path of an upgrade, from idea to release*

Idea · your own tools, · any language\
Locked in · no more changes, · then new tracks\
Exam · all cars, all tracks, · official program\
Rebuilt · in the project code, · same gain again\
Release · for every pilot, · credit to the author\
not passed: results are public, try again

**To pass, the new brain has to:**

- be faster on average than the current brain, across all test cars and tracks
- beat the current brain more often than it loses when they race in identical cars
- make no car more than 1% slower
- cause no more crashes and off-track moments than the current brain
- show these gains over at least five separate training runs, all of them reported
- be reproducible by others, with open training code and data

In the first two points, the gain has to be larger than chance alone would explain.

Some of the test tracks are generated only after a proposal is locked in, so nobody can prepare for them. And because an upgrade has to work for every car, no team can quietly tune the shared brain to suit its own.

**Use whatever tools you like.** Python, C++ or something else: your experiments are your business. What counts is how your trained network performs in our official program, on our test bench. To become part of a release, the training method is then rebuilt in the project’s own code, and the gain has to show up again. You can do that work yourself or leave it to someone else. The credit stays with you either way.

A release is always trained afresh. Two neural networks cannot be merged like two paragraphs of text, so what people share is methods, training code and data.

## How it is built

We start in simulation because it is cheap, safe and open to anyone with a computer. Simulation is the training ground, though, not the destination. The goal is real cars on real tracks.

### The race core

The race core is the referee’s foundation. It works out how every car moves, slides and collides. It will be the first piece of code we build.

| Planned feature | Value |
| --- | --- |
| Model car | 1:10 scale, about 58 cm long and 3.7 kg |
| Physics | 1,000 steps a second |
| Decisions of the brain | 50 a second |
| Cars at the start | Three types, clearly different in weight, balance, length and power |
| Target speed | A four-car race at least 100 times faster than real time on one processor core |

**A race you can check yourself.** The race log stores the start, the cars and every command. Anyone can feed it back into the race core and get the same race, down to the last bit. Along the way, the core compares digital fingerprints. If someone has changed a single command, the replay shows where the two versions part.

**The referee only reports facts.** The core says who touched whom, when and how hard. Deciding who was at fault is a separate step, so the rules can change without touching the physics.

### The brain grows up in two steps

The first version works with numbers instead of pictures, but only with what a camera on its own car could have seen: a limited view, slightly late and slightly wrong. That lets us work on racing before we work on images. The second version has to find out for itself, using real cameras. The principle is the one Tesla made famous: cameras in, a neural network in the middle, steering and speed out. We build it from open tools.

Laser scanners may serve as measuring instruments when we test the car. They are not part of the brain.

### The languages

| Part | Language | Why |
| --- | --- | --- |
| Race core, and running the brain | C | Runs almost anywhere, and we have shown that the results can match bit for bit |
| Training the brain | C++ | Connects directly to the race core and is fast on an ordinary computer |
| Controller in the car | C | The usual choice for small controllers |

C leaves room for memory mistakes, so every change will go through several automatic checks as well as human review. Training is the choice we are least sure about. Most research on camera-based driving is written in Python, and we will look at the question again before the camera version begins.

### The car

Sensors, computer and controls follow one standard, and each car comes with a short description of itself: size, weight, drive, sensor positions. The pilot learns the rest in practice laps.

**The emergency stop is separate.** On real vehicles it never depends on the brain or its cameras. A shared brain means a shared bug, so every car needs a way to stop that does not ask the brain for permission.

### Who writes the code

Much of the code will be written with the help of AI tools. A person reviews every change that goes in and answers for it.

## What we learn from others

We would rather stand on good work than repeat it. We use only what its authors have shared in public, and we respect their licences.

| Who | What they showed | What we take from it |
| --- | --- | --- |
| [Tesla](https://www.teslarati.com/tesla-vp-explains-why-end-to-end-ai-future-self-driving/) | One network that goes from cameras to controls, tested in a learned simulator | The overall principle, and testing every new version in simulation |
| [Tesla, 2021](https://kimbochen.github.io/blog/2021/11/09/tesla-ai-day-vision.html) | A queue of recent views that helps the car keep track of things it can no longer see | Working memory as part of the design |
| [Sony AI](https://arxiv.org/abs/2504.09021) | A camera driver that races from the back of a 20-car grid in Gran Turismo 7. Without memory it could not pass anyone | The coach that sees everything, and memory from the start |
| [RAPTOR](https://arxiv.org/abs/2509.11481) | One tiny network with a memory that flies ten different real drones | Proof that a small brain can adapt to many bodies |
| [MonoRace](https://arxiv.org/abs/2601.15222) | Winning real drone races with a single camera | Cameras can be enough at racing speed |
| [NVIDIA](https://developer.nvidia.com/blog/running-av-reasoning-models-within-onboard-compute-and-latency-limits/) | A driving model that learns in simulation from the results of its own actions | The training method. Its 160 to 190 milliseconds from picture to plan are too slow for a small race car |
| [Stockfish](https://chessprogramming.org/Stockfish_NNUE) | Volunteers train networks for a chess program, and test games decide which are released | Results decide, not opinions |

**What we cannot copy.** Tesla says its fleet delivers the equivalent of 500 years of driving every day. We have nothing like that, so simulation and public race logs have to fill the gap.

## Who owns it

Nobody, and everybody. The brain is a common good, open to all. It belongs to no person, company or group.

- **Code and trained brain:** MIT licence. Use it, change it, sell it, build on it.
- **Race logs and data:** CC0, which means no rights reserved.
- **Copyright line:** “The Roborace contributors”.
- **Car designs:** teams may keep them private. Only the car’s description and its race logs are public.

A brain that everyone must install gives real power to whoever releases it. We take that seriously. For now, a temporary steward looks after releases, and a steward is not an owner. Once there are three independent, active maintainers, every release needs at least two signatures, and the keys and the name move into joint care.

Season rules do not change mid-season, except to fix a safety or judging error, and then with a public explanation. Anyone may run an event under the common rules without asking permission.

## The road ahead

![Roadmap with five phases: 0 prove the idea, 1 online league, 2 first season and first real car, 3 real wheel-to-wheel racing, 4 electric karts. Each phase opens only when the one before it has passed its gate.](docs/whitepaper/roadmap.png)

*Roadmap: five phases, four gates*

There are no dates here on purpose. We would rather be honest about what has to be true next than guess when it will be.

Far beyond this plan lies the hope that a brain raised by racing could one day help move people and goods. That needs certification and a decision of its own. Until then, the code is not for public roads.

## What could go wrong

Plenty. These are the risks we take most seriously, and what we will do about each.

| Risk | When we will know | Our answer |
| --- | --- | --- |
| Races turn into processions | Phase 0 test races | Change the tracks, the power reserve and the car limits before any league starts |
| One brain cannot handle very different cars | Already visible with slippery cars; for certain when the first brain is trained | More varied practice, a bigger network, narrower limits on cars |
| Training works only by luck | When the first brain is trained | At least five runs for every result, with all of them published |
| What works in simulation fails on a real car | Phase 2 | Limited, noisy vision from the start, and a real car held against its simulated lap times |
| It is fair and clever, but dull to watch | Phase 0 viewer test | Rework the format before building anything bigger |
| The richest team always wins | Phase 1 | Limits on size, weight, energy and safety, plus balancing by race results |
| One bug hits every car at once | At any time | An independent emergency stop, staged tests and a frozen release for each event |
| Teams do not want a shared driver | Phase 0 interviews | Rethink the concept before spending money on training |
| Training costs too much | After the race core is measured | Run a small pilot first, then decide |

## Questions we cannot answer yet

If one of these keeps you awake, we would love to hear from you.

- Will races be exciting when every car has the same brain?
- What is the best way to turn a career of race logs into habits that viewers can recognise?
- How different can cars be before one brain stops coping?
- Does a pilot keep its character when it moves to a new car, or to a new release of the brain?
- Is a small car’s slipstream strong enough to help with overtaking?
- How much of what a brain learns in simulation survives on a real track?

## Where you come in

- **You build cars.** Tell us what would make you enter, and what would stop you.
- **You work on AI or robotics.** Help shape the brain, try to break our results, or point us to open work we should build on.
- **You run a track, a club or a university lab.** You could host one of the first events.
- **You love racing.** Watch the first test races and tell us honestly whether you were bored.
- **You represent a company.** Hardware, computing time and engineering advice will all be useful once there is something to test. Support buys no control over the brain.

The conversation is open on GitHub: [read the proposal and leave a comment](https://github.com/roborace/roborace/pull/1). The work itself lives in the [project repository](https://github.com/digirayc/roborace).

## Good to know

**Is there a company behind this?** No. Roborace is an open project that anyone can join, and it is not raising money. If it ever takes money, signs a partner, hires people or runs real cars near the public, a proper legal home comes first.

**Is this the old Roborace?** No. The project has no connection to the former Roborace company or to the RoboRacer (F1TENTH) series, and it does not use the old logo.

**If the brain is open, can I race my own version?** You can copy it, change it and use it anywhere you like. In a Roborace event, though, every car runs the official release. If your version is better, enter it as an upgrade.

**Can a team cheat by studying the brain?** Everyone can study it, and we hope everyone does. What nobody can do is change it quietly: each car’s copy is checked at the start, and every race can be replayed.

**Do the pilots talk to each other?** No. They share a brain the way twins share their genes. On track, each one is alone.

## A short glossary

| Word | What we mean by it |
| --- | --- |
| Brain | The shared driving software, the same release in every car |
| Pilot | One copy of the brain plus its own career memory |
| Release | An official version of the brain, frozen before an event |
| Neural network | A program that learns from practice instead of following written rules |
| Reinforcement learning | Learning by trial and error, guided by rewards |
| Working memory | What the brain keeps in mind from the last few seconds |
| Career memory | What a pilot carries over from its past races |
| Race core | The program that computes the physics of a race |
| Race log | The public record of a race, complete enough to run it again |
| Bit for bit | Identical down to the last digit inside the computer |

## Sources

- Grooten et al., 2025. [Racing 100 Unseen Vehicles with a Single Policy (SPARC)](https://arxiv.org/abs/2511.09737)
- [AnyCar](https://arxiv.org/abs/2409.15783), arXiv 2409.15783
- Eschmann, Albani and Loianno, 2025. [RAPTOR: A Foundation Policy for Quadrotor Control](https://arxiv.org/abs/2509.11481)
- Wurman et al., 2022. [Outracing champion Gran Turismo drivers with deep reinforcement learning](https://doi.org/10.1038/s41586-021-04357-7). Nature
- Lee et al., 2025. [A Champion-level Vision-based Reinforcement Learning Agent for Competitive Racing in Gran Turismo 7](https://arxiv.org/abs/2504.09021)
- Geles et al., 2026. [Superhuman Safe and Agile Racing through Multi-Agent Reinforcement Learning](https://arxiv.org/abs/2605.22748). Preprint
- Pasumarti, Bianchi and Loquercio, 2025. [Agile Flight Emerges from Multi-Agent Competitive Racing](https://arxiv.org/abs/2512.11781). Preprint
- Bahnam et al., 2026. [MonoRace: Winning Champion-Level Drone Racing with Robust Monocular AI](https://arxiv.org/abs/2601.15222). Preprint
- Liu et al., 2025. [LocoFormer: Generalist Locomotion via Long-context Adaptation](https://arxiv.org/abs/2509.23745)
- Laskowski et al., 2022. [The emergence and development of behavioral individuality in clonal fish](https://doi.org/10.1038/s41467-022-34113-y). Nature Communications, via PubMed
- Bell et al., 2016. [Formula for success: Multilevel modelling of Formula One Driver and Constructor performance, 1950–2014](https://doi.org/10.1515/jqas-2015-0050)
- Summerley and McDonald, 2024. [How Does the Saltybet Community Construct AI vs AI Spectatorship?](https://doi.org/10.1177/15554120241238262)
- YouGov, 2025. [Will robots make their way into sport?](https://yougov.com/en-us/articles/52918-will-robots-make-their-way-into-sports)
- Teslarati, 2025. [Tesla’s VP of AI on end-to-end driving](https://www.teslarati.com/tesla-vp-explains-why-end-to-end-ai-future-self-driving/)
- kimbochen, 2021. [Notes on the vision part of Tesla AI Day](https://kimbochen.github.io/blog/2021/11/09/tesla-ai-day-vision.html)
- NVIDIA. [Running AV reasoning models within onboard compute and latency limits](https://developer.nvidia.com/blog/running-av-reasoning-models-within-onboard-compute-and-latency-limits/)
- Chess Programming Wiki. [Stockfish NNUE](https://chessprogramming.org/Stockfish_NNUE)
- Bitcointalk, May 2024. [Uniting Humanity Through Decentralizing Autonomous Innovation](https://bitcointalk.org/index.php?topic=5496589). Anonymous forum post

### About our own numbers

The charts on pilot character and good racing come from a simplified model made in December 2026. It tests the logic of the idea using assumed values for cars, tracks and tyres, and it does not predict real races.

The tests of view, memory and grip come from a small experiment made in January 2027. One simplified car drove on endless random tracks. Each kind of driver was trained four times with [RLtools](https://github.com/rl-tools/rl-tools), an open C++ library, and then run by a separate program written in C.
