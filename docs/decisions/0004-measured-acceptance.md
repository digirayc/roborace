# Measured acceptance of upgrades

## Context

A shared brain that everyone must install gives real power to whoever decides what enters a release. Opinions and votes can favour a team, a fashion, or a lucky training run. The project needs a public exam that anyone can recompute.

## Decision

There is no voting. Brain upgrades are accepted by measured results. Anyone can propose an upgrade, and every upgrade sits the same exam against the current brain. To pass, the new brain has to be faster on average across all test cars and tracks, beat the current brain more often than it loses when they race in identical cars, make no car more than 1% slower, cause no more crashes and off-track moments, show the gains over at least five separate training runs with all of them reported, and be reproducible by others with open training code and data. In the first two tests, the gain has to be larger than chance alone would explain. Some test tracks are generated only after a proposal is locked in.

## Alternatives

- Accept upgrades by maintainer vote or community vote.
- Accept the best single training run.
- Let each team keep a private improvement.

## Consequences

The track decides, not a show of hands. An upgrade that does not pass goes back, with its results public. Because an upgrade must work for every car, no team can quietly tune the shared brain to suit its own. A release is always trained afresh; what people share is methods, training code and data.
