# routing_log_test

The synthesized routing runner may record many incremental admissions.
It must preserve the complete log needed to verify physical completion.
Keeping the full plaintext stream until process exit can exhaust scratch quotas.

## Fixture

Run the production capture helper against two short synthetic child processes.
The successful child writes a long routing trace and all six stage reports.
It reports the Clock sinks and one fully completed admission.
The failing child writes early trace lines and a final error to stderr.
It exits with a distinct nonzero status.
Both children use a temporary work directory.

## Checks

The successful capture writes a gzip stream while the child runs.
Its stored size is substantially below that of the repeated trace.
The ordinary routing verifier reads the compressed stream directly.
The clock count and stage timing reach the normal admission results.
The failing capture reports the tool's exit status and final diagnostic.
Earlier lines stay in the full archive and outside the terminal tail.
Merging stderr into the captured stream retains the error for diagnosis.

## History

The first 50k Spider mesh crossed a scratch file quota during a late stage.
Its router advanced to the next admission with missing lines in the plaintext log.
The fixture checks complete verification records and failure evidence under compression.
