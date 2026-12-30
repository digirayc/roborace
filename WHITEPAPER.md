# Roborace: one open brain, many different cars

Project whitepaper, version 1.0 · 30 December 2026

## The idea

**Roborace is an open racing series in which every car is driven by the same AI.** Nobody brings a secret driver. What differs is the car, and the life each copy of the AI has lived in it.

Three words carry the whole project:

- **The brain** is the shared driving software. It is open source, everyone develops it together, and installing it is your ticket to the grid.
- **The pilot** is one copy of the brain plus its own memory. It starts out like every other pilot and becomes its own character, race by race.
- **The car** is the pilot’s body. Teams design it, and this is where they can surprise everyone.

![Diagram. One shared brain, the same release for everyone, becomes three pilots, each with its own memory and its own car. They race, every pilot for itself. The public race logs feed each pilot's own memory and help everyone improve the brain.](docs/whitepaper/brain-pilots-cars.png)

*How the brain, the pilots and the cars fit together*

Most autonomous racing works the other way round: identical cars, and each team writes its own software. We share the driver and let the cars differ.

The project is young. Today it consists of an idea, a set of rules and a plan. No race software has been released yet, and this paper says plainly what is known, what is only a hunch and what still has to be tested.

## Why now

Racing cars without drivers is not a new idea, and we do not know who had it first. An earlier project, also called Roborace, built remarkable cars, but the company behind it is gone now.

When we shared our proposal, someone who had worked there until 2017 [answered in public](https://github.com/roborace/roborace/pull/1). Roborace was an attempt to build a show, he wrote, and in his view it never became fun to watch. We took that as our first lesson.

Our starting point was an [anonymous forum post](https://bitcointalk.org/index.php?topic=5496589) from May 2024. It imagines one open driving algorithm that a worldwide community builds together and nobody owns, with races and championships around it. It holds many more ideas than we could use here, and we recommend it as a source of inspiration. Not everything in it is part of this project.

Two things make this the right moment.

**One AI can now drive many machines.** Sony AI’s [SPARC](https://arxiv.org/abs/2511.09737) took about 100 cars it had never seen around a track in Gran Turismo 7, working out each car from how it responded. [AnyCar](https://arxiv.org/abs/2409.15783), from Carnegie Mellon, controls different small real cars with a single model.

**AI can now race, not just drive.** [GT Sophy](https://doi.org/10.1038/s41586-021-04357-7) beat top human players in Gran Turismo. In 2026, researchers in Zurich ran [real drone races](https://arxiv.org/abs/2605.22748) with up to four AI-flown drones on track at once.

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

## How it works

### On race day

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

### Someone to cheer for

People do watch AI compete. On [Saltybet](https://doi.org/10.1177/15554120241238262), a long-running channel where computer characters fight each other, viewers invent personalities for the fighters. The audience is loyal but small, usually a few hundred people. In a [2025 YouGov survey](https://yougov.com/en-us/articles/52918-will-robots-make-their-way-into-sports), one in three US sports fans showed some interest in a robot-only league, and 40% in humans competing against robots.

That is curiosity, not yet a fan base. Here is how we hope to earn one:

- **Pilots with a past.** Names, rivalries, bad days and comebacks, all of them real and on the record.
- **An open mind on screen.** Because the brain is open, we can show what a pilot is planning: “saving tyres, attacking in two corners”.
- **Human against AI,** as exhibition races alongside the championship.

Before any league starts, we will show test races to 30 people from outside the project. If fewer than half want to see the next one, or cannot say who they were rooting for, we change the format first.

One thing we will not do is hand out random bonuses to spice things up. That makes a lottery, not a sport.

## How the brain gets better

The track decides, not a vote. Anyone can propose an upgrade, and it is accepted when it:

- is faster on average than the current brain, across all test cars and tracks
- beats the current brain more often than it loses when they race in identical cars
- makes no car clearly slower or less safe
- can be reproduced by others, with open training code and data

Some of the test tracks are generated only after a proposal is locked in, so nobody can prepare for them. And because an upgrade has to work for every car, no team can quietly tune the shared brain to suit its own.

Opponents matter in training as well. A brain that only ever races its own copy gets used to its own habits. Ours will train against older versions of itself, a simple rule-based driver and cars of many kinds.

## How it is built

We start in simulation because it is cheap, safe and open to anyone with a computer. Simulation is the training ground, though, not the destination. The goal is real cars on real tracks.

**The race core** is the referee’s foundation. It computes the physics so precisely that replaying a race gives exactly the same result, down to the last bit, on any supported computer. If you doubt a result, you can run it again yourself.

**The brain grows up in two steps.** The first version is told exactly where its own car and its nearby rivals are, which lets us work on racing before we work on seeing. The second version has to find out for itself, using cameras. The principle is the one Tesla made famous: cameras in, a neural network in the middle, steering and speed out. We build it from open tools.

**The car speaks a common language.** Sensors, computer and controls follow one standard, and each car comes with a short description of itself: size, weight, drive, sensor positions. The pilot learns the rest in practice laps.

**The emergency stop is separate.** On real vehicles it never depends on the brain. A shared brain means a shared bug, so every car needs a way to stop that does not ask the brain for permission.

Much of the code will be written with the help of AI tools. A person reviews every change that goes in and answers for it.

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
| One brain cannot handle very different cars | When the first brain is trained | Narrow the limits on cars, and give the brain a longer memory |
| It is fair and clever, but dull to watch | Phase 0 viewer test | Rework the format before building anything bigger |
| The richest team always wins | Phase 1 | Limits on size, weight, energy and safety, plus balancing by race results |
| One bug hits every car at once | At any time | An independent emergency stop, staged tests and a frozen release for each event |
| Teams do not want a shared driver | Phase 0 interviews | Rethink the concept before spending money on training |
| Training costs too much | After the race core is measured | Run a small pilot first, then decide |

## Where you come in

- **You build cars.** Tell us what would make you enter, and what would stop you.
- **You work on AI or robotics.** Help shape the brain, or point us to open work we should build on.
- **You run a track, a club or a university lab.** You could host one of the first events.
- **You love racing.** Watch the first test races and tell us honestly whether you were bored.
- **You represent a company.** Hardware, computing time and engineering advice will all be useful once there is something to test. Support buys no control over the brain.

The conversation is open on GitHub: [read the proposal and leave a comment](https://github.com/roborace/roborace/pull/1). The work itself lives in the [project repository](https://github.com/digirayc/roborace).

## Good to know

**Is there a company behind this?** No. Roborace is an open project that anyone can join, and it is not raising money. If it ever takes money, signs a partner, hires people or runs real cars near the public, a proper legal home comes first.

**Is this the old Roborace?** No. The project has no connection to the former Roborace company or to the RoboRacer (F1TENTH) series, and it does not use the old logo.

## Sources

- Grooten et al., 2025. [Racing 100 Unseen Vehicles with a Single Policy (SPARC)](https://arxiv.org/abs/2511.09737)
- [AnyCar](https://arxiv.org/abs/2409.15783), arXiv 2409.15783
- Wurman et al., 2022. [Outracing champion Gran Turismo drivers with deep reinforcement learning](https://doi.org/10.1038/s41586-021-04357-7). Nature
- Geles et al., 2026. [Superhuman Safe and Agile Racing through Multi-Agent Reinforcement Learning](https://arxiv.org/abs/2605.22748). Preprint
- Liu et al., 2025. [LocoFormer: Generalist Locomotion via Long-context Adaptation](https://arxiv.org/abs/2509.23745)
- Laskowski et al., 2022. [The emergence and development of behavioral individuality in clonal fish](https://doi.org/10.1038/s41467-022-34113-y). Nature Communications, via PubMed
- Summerley and McDonald, 2024. [How Does the Saltybet Community Construct AI vs AI Spectatorship?](https://doi.org/10.1177/15554120241238262)
- YouGov, 2025. [Will robots make their way into sport?](https://yougov.com/en-us/articles/52918-will-robots-make-their-way-into-sports)
- Bitcointalk, May 2024. [Uniting Humanity Through Decentralizing Autonomous Innovation](https://bitcointalk.org/index.php?topic=5496589). Anonymous forum post

The two charts come from our own simplified model. It tests the logic of the idea using assumed values for cars, tracks and tyres, and it does not predict real races.
