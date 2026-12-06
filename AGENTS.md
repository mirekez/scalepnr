* When you explain a problem - unpack your understanding to twice more words than you have, to make it human readable and explain what is the cause
* Never implement new temporary containers with transactions and rollbacks where code does direct immediate changes. Always ask me if you want to make any transaction-like code with rollbacks/commits
* Use clear naming of variables, classes/structs, functions and files, dont leave them with old names if they changed their purpose, move them into other files if they are not in correct place
* Sustain one .md file per each test with same name as the test name, keeping 30-lines description of test purpose and explaining how it reveals problems and checks focused functionality and store its very short history
* We prefer recursion for all route searchers, just to let all state-variables to be explicitly shown as local variables and saved on stack during deeper state iteration
* Dont accumulate variables and states of path/frame/anchor in global structs - move them into right place in recursive function where they only used
* For each function and method you edit, make the comment behind it: 1st line - what purpose of that function, 2nd line - all places who uses this function, 3rd line - only if it's less than 50 lines length and cycles exist there: why this function cant work without cycles, why impossible to calculate same set as result of bitwise operations
* Follow this terms: 'landing' - point where fastSearch switched to fullSearch, 'parking' - temporary work reschedule - requeue to some structures (not local)
* Remove all parkings! Each stayed work must stay in recursion. Forbid rescheduling and requeue.
