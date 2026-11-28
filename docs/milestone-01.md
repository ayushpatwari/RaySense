# Milestone 1: environment and window

Objective: build, run, debug, and understand the minimal SFML application.

Functional requirements: C++20; a 1000 × 700 client area at startup; a dark
background; continuous event processing; close button exits successfully.

C++ concepts: automatic storage duration and RAII (the window owns its native
resources); stack objects; member calls; const local values; optional events;
templates (`is<sf::Event::Closed>()`); nested loops. No geometry is needed yet;
RGB components specify the background color.

Expected visual behavior: one empty dark window titled RaySense.

Acceptance/manual tests:
1. Configure and build Debug successfully with compiler warnings enabled.
2. Launch; confirm the client area is 1000 × 700 and the background is dark.
3. Move/resize/minimize/restore the window; it remains responsive.
4. Close using the title-bar button; process exits with code 0.
5. Run again to confirm resources were released normally.
6. Set a breakpoint at `window.clear`, press F5, and inspect the call stack.

First independent assignment (stay within this milestone): explain why
`pollEvent()` is inside a loop, why events must be processed even when nothing
is drawn, and how RAII releases the window. Then choose your own dark RGB
background and window title, rebuild, and repeat the manual tests. Submit your
small diff and explanations for review before moving to world rendering.
