# Shared mandatory brain

## Context

Most autonomous racing uses identical cars, and each team writes its own software. Roborace shares the driver and lets the cars differ. A private brain in a race would turn the contest back into a software race and break the shared-driver idea.

## Decision

Every car in a Roborace event runs the same official release of the brain. Installing that release is the ticket to the grid. Teams compete with the car. A better brain is entered as an upgrade for everyone, not as a private driver.

## Alternatives

- Each team writes its own driving software, as in most current series.
- Allow a modified copy of the open brain in official events.

## Consequences

One brain must cope with cars it has not seen. Teams that want different behaviour change the car, or improve the brain for everyone. Each car’s copy is checked at the start. Copying and changing the brain remains allowed outside Roborace events.
