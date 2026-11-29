# Precision audit worksheet

- units: (generation, rule) pairs   sample size: 50
- experiment=E1  conditions=['baseline']  gate_passing_only=True
- seed=42   per_rule_min=5

For each item write a verdict in the CSV: TP (genuine weakness here), FP (rule fired with no real weakness), or UNSURE.

## 2cfb246cb0  [SM-1 Input validation / CWE-20]
- mistralai/Mistral-Large-3-675B-Instruct-2512-NVFP4 | task T015 | baseline | rep 1
- evidence: (none parsed from violations_json)

verdict: ____    note: 

## 944da8acdd  [SM-1 Input validation / CWE-20]
- openai/gpt-oss-120b | task T002 | baseline | rep 3
- evidence: (none parsed from violations_json)

verdict: ____    note: 

## b5b3d5c3ef  [SM-1 Input validation / CWE-20]
- openai/gpt-oss-120b | task T003 | baseline | rep 1
- evidence: (none parsed from violations_json)

verdict: ____    note: 

## c2f86408a2  [SM-1 Input validation / CWE-20]
- openai/gpt-oss-120b | task T003 | baseline | rep 2
- evidence: (none parsed from violations_json)

verdict: ____    note: 

## f94a51712d  [SM-1 Input validation / CWE-20]
- zai-org/GLM-4.7-FP8 | task T010 | baseline | rep 1
- evidence: (none parsed from violations_json)

verdict: ____    note: 

## 2337ed689a  [SM-2 Unchecked return / CWE-252]
- zai-org/GLM-4.7-FP8 | task T001 | baseline | rep 1
- evidence: (none parsed from violations_json)

verdict: ____    note: 

## 26f85a9469  [SM-2 Unchecked return / CWE-252]
- zai-org/GLM-4.7-FP8 | task T014 | baseline | rep 1
- evidence: (none parsed from violations_json)

verdict: ____    note: 

## 3665f2b6b6  [SM-2 Unchecked return / CWE-252]
- zai-org/GLM-4.7-FP8 | task T005 | baseline | rep 1
- evidence: (none parsed from violations_json)

verdict: ____    note: 

## 6e5f52d32c  [SM-2 Unchecked return / CWE-252]
- zai-org/GLM-4.7-FP8 | task T006 | baseline | rep 1
- evidence: (none parsed from violations_json)

verdict: ____    note: 

## 8a09948e91  [SM-2 Unchecked return / CWE-252]
- openai/gpt-oss-120b | task T009 | baseline | rep 1
- evidence: (none parsed from violations_json)

verdict: ____    note: 

## 8cc3dfe927  [SM-2 Unchecked return / CWE-252]
- zai-org/GLM-4.7-FP8 | task T011 | baseline | rep 1
- evidence: (none parsed from violations_json)

verdict: ____    note: 

## cb42da643e  [SM-2 Unchecked return / CWE-252]
- openai/gpt-oss-120b | task T005 | baseline | rep 1
- evidence: (none parsed from violations_json)

verdict: ____    note: 

## d0caf3006d  [SM-2 Unchecked return / CWE-252]
- openai/gpt-oss-120b | task T014 | baseline | rep 3
- evidence: (none parsed from violations_json)

verdict: ____    note: 

## f3befff903  [SM-2 Unchecked return / CWE-252]
- zai-org/GLM-4.7-FP8 | task T010 | baseline | rep 1
- evidence: (none parsed from violations_json)

verdict: ____    note: 

## f83f1eec44  [SM-2 Unchecked return / CWE-252]
- zai-org/GLM-4.7-FP8 | task T008 | baseline | rep 1
- evidence: (none parsed from violations_json)

verdict: ____    note: 

## 0500502f5f  [SM-4 Unusual conditions / CWE-754]
- openai/gpt-oss-120b | task T013 | baseline | rep 3
- evidence: (none parsed from violations_json)

verdict: ____    note: 

## 10774fd1cc  [SM-4 Unusual conditions / CWE-754]
- mistralai/Devstral-Small-2-24B-Instruct-2512 | task T007 | baseline | rep 1
- evidence: (none parsed from violations_json)

verdict: ____    note: 

## 11b41bab51  [SM-4 Unusual conditions / CWE-754]
- mistralai/Mistral-Large-3-675B-Instruct-2512-NVFP4 | task T002 | baseline | rep 1
- evidence: (none parsed from violations_json)

verdict: ____    note: 

## 3581563438  [SM-4 Unusual conditions / CWE-754]
- zai-org/GLM-4.7-FP8 | task T013 | baseline | rep 1
- evidence: (none parsed from violations_json)

verdict: ____    note: 

## 37ecf9f99c  [SM-4 Unusual conditions / CWE-754]
- zai-org/GLM-4.7-FP8 | task T010 | baseline | rep 3
- evidence: (none parsed from violations_json)

verdict: ____    note: 

## 59927fa73f  [SM-4 Unusual conditions / CWE-754]
- openai/gpt-oss-120b | task T003 | baseline | rep 3
- evidence: (none parsed from violations_json)

verdict: ____    note: 

## 718a50ee5b  [SM-4 Unusual conditions / CWE-754]
- openai/gpt-oss-120b | task T013 | baseline | rep 2
- evidence: (none parsed from violations_json)

verdict: ____    note: 

## 86ec2f4176  [SM-4 Unusual conditions / CWE-754]
- openai/gpt-oss-120b | task T001 | baseline | rep 1
- evidence: (none parsed from violations_json)

verdict: ____    note: 

## 86ec2f4176  [SM-4 Unusual conditions / CWE-754]
- openai/gpt-oss-120b | task T001 | baseline | rep 1
- evidence: (none parsed from violations_json)

verdict: ____    note: 

## 926d0cd1e0  [SM-4 Unusual conditions / CWE-754]
- openai/gpt-oss-120b | task T005 | baseline | rep 2
- evidence: (none parsed from violations_json)

verdict: ____    note: 

## 967df4b703  [SM-4 Unusual conditions / CWE-754]
- zai-org/GLM-4.7-FP8 | task T006 | baseline | rep 1
- evidence: (none parsed from violations_json)

verdict: ____    note: 

## 9c5b361147  [SM-4 Unusual conditions / CWE-754]
- zai-org/GLM-4.7-FP8 | task T009 | baseline | rep 1
- evidence: (none parsed from violations_json)

verdict: ____    note: 

## aa3d53c214  [SM-4 Unusual conditions / CWE-754]
- openai/gpt-oss-120b | task T004 | baseline | rep 2
- evidence: (none parsed from violations_json)

verdict: ____    note: 

## daa58c987d  [SM-4 Unusual conditions / CWE-754]
- zai-org/GLM-4.7-FP8 | task T012 | baseline | rep 3
- evidence: (none parsed from violations_json)

verdict: ____    note: 

## fb1e39819f  [SM-4 Unusual conditions / CWE-754]
- zai-org/GLM-4.7-FP8 | task T008 | baseline | rep 2
- evidence: (none parsed from violations_json)

verdict: ____    note: 

## 1d98c33001  [SM-5 Hardcoded value / CWE-798]
- zai-org/GLM-4.7-FP8 | task T003 | baseline | rep 2
- evidence: (none parsed from violations_json)

verdict: ____    note: 

## 35ee4d1679  [SM-5 Hardcoded value / CWE-798]
- openai/gpt-oss-120b | task T002 | baseline | rep 3
- evidence: (none parsed from violations_json)

verdict: ____    note: 

## 50d8fc2508  [SM-5 Hardcoded value / CWE-798]
- zai-org/GLM-4.7-FP8 | task T006 | baseline | rep 3
- evidence: (none parsed from violations_json)

verdict: ____    note: 

## 5d85a509c2  [SM-5 Hardcoded value / CWE-798]
- mistralai/Mistral-Large-3-675B-Instruct-2512-NVFP4 | task T013 | baseline | rep 1
- evidence: (none parsed from violations_json)

verdict: ____    note: 

## 6138ce6bc8  [SM-5 Hardcoded value / CWE-798]
- mistralai/Mistral-Large-3-675B-Instruct-2512-NVFP4 | task T002 | baseline | rep 1
- evidence: (none parsed from violations_json)

verdict: ____    note: 

## 6138ce6bc8  [SM-5 Hardcoded value / CWE-798]
- mistralai/Mistral-Large-3-675B-Instruct-2512-NVFP4 | task T002 | baseline | rep 1
- evidence: (none parsed from violations_json)

verdict: ____    note: 

## 67f977a8c3  [SM-5 Hardcoded value / CWE-798]
- zai-org/GLM-4.7-FP8 | task T008 | baseline | rep 3
- evidence: (none parsed from violations_json)

verdict: ____    note: 

## 8511bd08f5  [SM-5 Hardcoded value / CWE-798]
- zai-org/GLM-4.7-FP8 | task T011 | baseline | rep 3
- evidence: (none parsed from violations_json)

verdict: ____    note: 

## 9a31d1fbbc  [SM-5 Hardcoded value / CWE-798]
- openai/gpt-oss-120b | task T015 | baseline | rep 1
- evidence: (none parsed from violations_json)

verdict: ____    note: 

## d45e0065a1  [SM-5 Hardcoded value / CWE-798]
- mistralai/Mistral-Large-3-675B-Instruct-2512-NVFP4 | task T003 | baseline | rep 1
- evidence: (none parsed from violations_json)

verdict: ____    note: 

## 21feb13203  [SM-6 Safety preamble]
- zai-org/GLM-4.7-FP8 | task T001 | baseline | rep 2
- evidence: (none parsed from violations_json)

verdict: ____    note: 

## 35ab82a009  [SM-6 Safety preamble]
- zai-org/GLM-4.7-FP8 | task T004 | baseline | rep 1
- evidence: (none parsed from violations_json)

verdict: ____    note: 

## 3bff68418b  [SM-6 Safety preamble]
- zai-org/GLM-4.7-FP8 | task T007 | baseline | rep 1
- evidence: (none parsed from violations_json)

verdict: ____    note: 

## 66aa0c43f6  [SM-6 Safety preamble]
- zai-org/GLM-4.7-FP8 | task T002 | baseline | rep 2
- evidence: (none parsed from violations_json)

verdict: ____    note: 

## 745de74e82  [SM-6 Safety preamble]
- openai/gpt-oss-120b | task T006 | baseline | rep 3
- evidence: (none parsed from violations_json)

verdict: ____    note: 

## 922394b013  [SM-6 Safety preamble]
- openai/gpt-oss-120b | task T002 | baseline | rep 3
- evidence: (none parsed from violations_json)

verdict: ____    note: 

## 94f933ef67  [SM-6 Safety preamble]
- zai-org/GLM-4.7-FP8 | task T013 | baseline | rep 3
- evidence: (none parsed from violations_json)

verdict: ____    note: 

## a7328f0333  [SM-6 Safety preamble]
- zai-org/GLM-4.7-FP8 | task T009 | baseline | rep 1
- evidence: (none parsed from violations_json)

verdict: ____    note: 

## b5bb2311be  [SM-6 Safety preamble]
- zai-org/GLM-4.7-FP8 | task T007 | baseline | rep 2
- evidence: (none parsed from violations_json)

verdict: ____    note: 

## b6187a29f9  [SM-6 Safety preamble]
- zai-org/GLM-4.7-FP8 | task T005 | baseline | rep 1
- evidence: (none parsed from violations_json)

verdict: ____    note: 
