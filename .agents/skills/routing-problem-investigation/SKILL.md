---
name: routing-problem-investigation
description: How to deal with problems in routing of nets which leads to routing errors or timeouts
---

# Routing problem investigation

1. From very beginning lets reproduce the problem in a new regression test with the name src/tests/routing/current_problem.cpp.
  For this you need to enable full Tiles and Crossbars state dumping in C++ code just before it meets problem net's routing task.
  Be sure you inserted trap to the right stage for that particular net routing. Then rerun original execution and grab full situation state before routing of the net started.
  Then prepare a new src/tests/routing/current_problem.cpp regression test or overwrite previous and fill it with current problem grabbed state and check that it reproduces original problem.
  If there is a problem in reproducing original situation and original failing result then you need to investigate the difference and make several experiments and see if you need to rerun and grab situation better.
  If you managed to repeat original problem in a regression test then go to step 2, otherwise retry step 1.
  Never store real Crossbar's node names in tests since tool is vendor agnostic, you can give generated names to nodes.
2. Start working with the new regression test src/tests/routing/current_problem.cpp and see why it meets routing problem:
2.1. If the problem is failed routing then you need to deeply verbose and analyze decisions during full regression test routing attempt and per each sub-net attempt check:
2.1.1. Was it reasonable to make search this way?
2.1.2. Did we try all possible branches on each node branching point? Did angle direction work correctly during fast search? Did we init local search in Crossbar after all fast search branches?
2.1.3. Did we limit search scope reasonably considering possible ways to route this sub-net?
2.1.4. Make some paths between required endpoints yourself using leased/allocated/busy/reserved nodes and deadends and make audit for all these nodes if they are really occupied or possible leaked.
  Also consider routing problems/bugs over fragments already belonging to same net if there some retained routing part
2.1.5. Make attempts to find path through available nodes in Crossbars and in Fabric yourself
2.1.5.1. If you can find available path yourself then make investigation why code failed to find this path and wasnt some limitations too strict?
2.1.5.1. If you cant find available path youself then think how this situation could be solved in general
2.1.6. If you see obvious bug or algorithm weakness or inefficiency and can repair it yourself in bounds of current doc/routing*.md architecture - fix it
2.1.7. If you dont see a solution without breaking architecture - report to a user
2.1.8. If you can fix occupation/reservation/deadends bugs keeping architecture - do it and retry test, but be prepared to rollback if it does not help (you probably was too optimistic)
2.2. If the problem is a timeout:
2.2.1. Analyze reasoning about branches tried during search and limitations, did it do any monkey work or redundant work?
2.2.2. Analyze if there was ability to save some part of large routing fragments we unrouted for nothing and to maximize reuse somehow
2.2.3. Analyze the order of tried branches, probably some of them were not best to try in first order and check if angle direction works correctly for fast search? Did we init local search in Crossbar only after all fast search branches?
2.2.4. If everything looks reasonable then profile performance during test and find where it spends most of time and which algorithms we can speedup significantly but keep architecture
2.2.5. If you see fixing/strengthening possibility keeping current architecture described in doc/routing*.md then fix it
3. If you applied fix or want to try/experiment more then rerun test and repeat step 2 if it does not work still
4. If test works then rerun original execution and if it does not work then you need to do final investigation why particular problem fixed in the regression test and does not work in general run
5. If problem is solved then prepare your suggestion if you think we need to install this new regression tests into the project with a good name (which?).
  Do this only if test is really unique and reproduces a complex problem we cant reproduce with a simple test, otherwise:
5.1. Consider reproducing the same problem with an older already existent test by strenghtening it
5.2. Or consider reproducing the problem with a smaller test which reproduces only one bug
5.3. Otherwise try taking only a rectangle part of Crossbars states from src/tests/routing/current_problem.cpp into a new test to reduce it's size and check that it reproduces original problem too
6. Ask for user's decision about commiting a new test into the project or investigation continuation
