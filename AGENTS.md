## Speaking rules

- Try to explain details in each sentence to user, dont be too laconic. Make less sentences but fill each with full situation explanation, not just results

## Coding rules

- Use clear naming of variables, classes/structs, functions and files, dont leave them with old names if they changed their purpose, move them into other files if they are not in correct place. Dont use overloading of same names
- Sustain one .md file per each test with same name as the test name, keeping 30-lines description of test purpose and explaining how it reveals problems and checks focused functionality and store its very short history
- We prefer recursion for all routing searchers, just to let all state variables to be explicitly shown as local variables and saved on stack during deeper state iteration
- Dont accumulate variables and states in global structs or dynamic objects if you can move them into a local place in recursive function where they only needed temporarily
- For each function and method you edit, make the comment before it: 1st line - what purpose of that function, 2nd line - all places who uses this function
- Routing task rescheduling is allowed only into substages like Trunk Moving and Fanouts Moving. All other places must finish routing task in recursive stack or throw error
- Respect doc/routing*.md archirecture and call stack. Maximize engines/algorithms reuse and keep watching that same code is not copied in different functions

## Skills

- For any routing problem investigation during larger tests/examples/projects evaluation follow 'routing-problem-investigation' skill in '.agents/skills/routing-problem-investigation/SKILL.md'
