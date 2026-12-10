# Stage 1 独立审阅任务

Act as the independent paper architect/reviewer requested by the experiment-result-to-claim skill. Read only the Stage 1 artifacts, especially comparison_p0_p3.json, qualification.json, and the two P0 balance diagnostics. Assess the user's corrected claims: observed joint planning value vs each comparator, whether superadditivity is necessary, S3 with/without post objective, and scope of numerical qualification caveat. Return verdict yes/partial/no, confidence, supported evidence, caveats and any genuine evidence gaps. Do not edit files, run simulation, push, or create a report artifact. The root agent will record the independent review and handle numerical diagnostics separately.

输入清单及哈希见 [inputs.json](inputs.json)。
