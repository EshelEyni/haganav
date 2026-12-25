# Long AI-car stands on main 4d36687 (triage, 2026-12-11)

Release build, `--map data\rosh-haayin.json --headless --frames 36000`, 16 starts. All 16 runs pass.
A stand is a time when an AI car moves below 0.5 m/s. Only stands over 60 s are listed.
A local, uncommitted tracer logged why each car waited (gap target, junction rule and blocker, detour plan failures, stuck/stranded/knot state).
No stand over 60 s in: default, -156.8,134.7, 0,0, 100,0, -400,300, 110.2,-57.0, -300,0.

Total: 111 stands, 11944 stand-seconds, in 9 runs.

| Run | Start | Car | Seconds | Frames | Position | Cause | Issue |
| --- | ---: | ---: | ---: | ---: | --- | --- | --- |
| 400,100 | 7213 | 3030 | 61.4 | 3683 | (583.9,65.0) | held at junction z387 (rule 1) by AI car 3017, which is stuck behind car 694 | #252 |
| 400,100 | 8050 | 3017 | 181.3 | 10880 | (603.2,50.8) | stuck behind parked car 694 (pushed 19.4 m into the lane) before junction z387; every pass ends in the zone | #246 |
| 400,100 | 8363 | 3019 | 76.8 | 4611 | (609.6,44.0) | queued behind stuck 3017 (car 694 before z387); its own passes end in the zone | #246 |
| 400,100 | 11022 | 3028 | 96.1 | 5764 | (583.9,65.0) | held at junction z387 (rule 1) by AI car 3017, which is stuck behind car 694 | #252 |
| 400,100 | 13001 | 3019 | 98.8 | 5930 | (609.3,44.7) | queued behind stuck 3017 (car 694 before z387); its own passes end in the zone | #246 |
| -500,100 | 6377 | 3001 | 63.1 | 3784 | (-543.5,144.2) | stuck behind car 532 (player left it, 39.6 m from its spot); passes blocked by cars that detour the other way around 532 | #249 |
| -500,100 | 8532 | 3036 | 96.1 | 5764 | (-535.3,127.7) | stuck behind car 532 (player left it, 39.6 m from its spot); passes blocked by cars that detour the other way around 532 | #249 |
| -500,100 | 8809 | 3027 | 90.6 | 5435 | (-607.9,136.9) | held at junction z1371 (rule 2/1) by AI cars pressed on the building at (-614,155) | #260 |
| -500,100 | 9581 | 3017 | 78.6 | 4714 | (-532.3,118.8) | stuck behind car 532 (player left it, 39.6 m from its spot); passes blocked by cars that detour the other way around 532 | #249 |
| -500,100 | 9886 | 3033 | 73.5 | 4410 | (-529.3,110.0) | stuck behind car 532 (player left it, 39.6 m from its spot); passes blocked by cars that detour the other way around 532 | #249 |
| -500,100 | 9933 | 3005 | 82.7 | 4964 | (-643.0,138.4) | held at junction z1371 (rule 2/1) by AI cars pressed on the building at (-614,155) | #260 |
| -500,100 | 14402 | 3000 | 108.3 | 6500 | (-607.9,136.9) | held at junction z1371 (rule 2/1) by AI cars pressed on the building at (-614,155) | #260 |
| -500,100 | 16287 | 3011 | 110.0 | 6601 | (-643.0,138.4) | held at junction z1371 (rule 2/1) by AI cars pressed on the building at (-614,155) | #260 |
| -500,100 | 19018 | 3039 | 283.0 (to run end) | 16981 | (-543.5,144.2) | stuck behind car 532; left passes blocked by car 3018's frozen detour region, right by stuck cars | #242 |
| -500,100 | 20070 | 3001 | 265.5 (to run end) | 15929 | (-547.6,152.6) | stuck behind car 532; left passes blocked by car 3018's frozen detour region, right by stuck cars | #242 |
| -500,100 | 20143 | 3031 | 74.1 | 4444 | (-535.3,127.6) | stuck behind car 532 (player left it, 39.6 m from its spot); passes blocked by cars that detour the other way around 532 | #249 |
| -500,100 | 20194 | 3018 | 263.4 (to run end) | 15805 | (-562.5,177.3) | on a detour; a pedestrian stands at its front bumper for good (crossing mutual wait) | #242 |
| -500,100 | 21122 | 3021 | 247.9 (to run end) | 14877 | (-551.6,161.0) | stuck behind car 532; left passes blocked by car 3018's frozen detour region, right by stuck cars | #242 |
| -500,100 | 24769 | 3009 | 187.2 (to run end) | 11230 | (-607.9,136.6) | held at junction z1371 (rule 2/1) by AI cars pressed on the building at (-614,155) | #260 |
| -500,100 | 25110 | 3003 | 106.7 | 6399 | (-642.9,138.4) | held at junction z1371 (rule 2/1) by AI cars pressed on the building at (-614,155) | #260 |
| -500,100 | 31816 | 3014 | 69.7 (to run end) | 4183 | (-643.0,138.4) | held at junction z1371 (rule 2/1) by AI cars pressed on the building at (-614,155) | #260 |
| 100,-300 | 1968 | 3025 | 78.9 | 4735 | (67.8,-288.7) | queue behind car 38 (player left it, turned); head car's right pass blocked by people and incoming cars, left pass needs 4.8-5.6 m back-up (> kMaxBackUp) | #249 |
| 100,-300 | 1992 | 3026 | 78.9 | 4732 | (71.5,-282.2) | queue behind car 38 (player left it, turned); head car's right pass blocked by people and incoming cars, left pass needs 4.8-5.6 m back-up (> kMaxBackUp) | #249 |
| 100,-300 | 2014 | 3027 | 78.8 | 4729 | (75.3,-275.7) | queue behind car 38 (player left it, turned); head car's right pass blocked by people and incoming cars, left pass needs 4.8-5.6 m back-up (> kMaxBackUp) | #249 |
| 100,-300 | 2034 | 3028 | 78.8 | 4727 | (79.0,-269.1) | queue behind car 38 (player left it, turned); head car's right pass blocked by people and incoming cars, left pass needs 4.8-5.6 m back-up (> kMaxBackUp) | #249 |
| 100,-300 | 2053 | 3024 | 65.8 | 3948 | (82.2,-262.3) | queue behind car 38 (player left it, turned); head car's right pass blocked by people and incoming cars, left pass needs 4.8-5.6 m back-up (> kMaxBackUp) | #249 |
| 100,-300 | 2257 | 3023 | 73.6 | 4414 | (64.2,-295.1) | queue behind car 38 (player left it, turned); head car's right pass blocked by people and incoming cars, left pass needs 4.8-5.6 m back-up (> kMaxBackUp) | #249 |
| 100,-300 | 4677 | 3016 | 65.7 | 3942 | (48.4,-315.4) | behind car 37 (player left it, turned 136 deg); passes need 4.4-14 m back-up, short one blocked by a stuck car | #249 |
| 100,-300 | 4723 | 3019 | 64.9 | 3894 | (52.6,-310.8) | behind car 37 (player left it, turned 136 deg); passes need 4.4-14 m back-up, short one blocked by a stuck car | #249 |
| 100,-300 | 11106 | 3027 | 104.9 | 6295 | (-18.9,-348.5) | queue behind the 3001/3007 knot | #264 |
| 100,-300 | 12055 | 3018 | 181.6 | 10897 | (17.5,-336.0) | queue behind the 3001/3007 knot | #264 |
| 100,-300 | 12079 | 3017 | 180.6 | 10838 | (10.7,-339.1) | queue behind the 3001/3007 knot | #264 |
| 100,-300 | 14199 | 3007 | 84.5 | 5068 | (25.4,-331.0) | AI cars 3001 and 3007 knot near car 38, both off their lines; knot rule cannot free them | #264 |
| 100,-300 | 14199 | 3001 | 145.9 | 8753 | (22.0,-334.0) | AI cars 3001 and 3007 knot near car 38, both off their lines; knot rule cannot free them | #264 |
| 100,-300 | 15085 | 3021 | 131.3 | 7879 | (31.2,-326.5) | queue behind the 3001/3007 knot | #264 |
| 100,-300 | 15150 | 3026 | 130.1 | 7808 | (37.1,-322.2) | queue behind the 3001/3007 knot | #264 |
| 100,-300 | 15207 | 3011 | 129.1 | 7745 | (42.7,-317.5) | queue behind the 3001/3007 knot | #264 |
| 100,-300 | 15260 | 3022 | 128.1 | 7683 | (48.1,-312.6) | queue behind the 3001/3007 knot | #264 |
| 100,-300 | 15312 | 3037 | 127.0 | 7619 | (53.7,-307.8) | queue behind the 3001/3007 knot | #264 |
| 100,-300 | 15357 | 3012 | 126.0 | 7560 | (59.0,-302.8) | queue behind the 3001/3007 knot | #264 |
| 100,-300 | 15403 | 3000 | 125.0 | 7503 | (63.3,-296.6) | queue behind the 3001/3007 knot | #264 |
| 100,-300 | 19294 | 3007 | 61.0 | 3660 | (25.1,-330.6) | AI cars 3001 and 3007 knot near car 38, both off their lines; knot rule cannot free them | #264 |
| 100,-300 | 23261 | 3015 | 155.4 | 9324 | (19.9,-334.9) | stuck behind car 38; its pass is blocked by car 3003, which waits at junction z90 for stuck car 3011 (circular wait) | #252 |
| 100,-300 | 25511 | 3003 | 79.4 | 4763 | (12.6,-335.8) | held at junction z90 (rule 1) by stuck AI car 3011 | #252 |
| 100,-300 | 25838 | 3034 | 72.3 | 4341 | (-18.9,-348.5) | held at z90 (rule 2) by the stuck queue of the 3015/3003/3011 circle | #252 |
| 300,-200 | 2479 | 3012 | 94.5 | 5673 | (376.5,-152.5) | stuck behind parked car 1353 (pushed 14.6 m into the lane); all 4 passes blocked by passing cars | #249 |
| 300,-200 | 4505 | 3019 | 60.8 | 3647 | (368.4,-147.6) | stuck behind parked car 1353 (pushed 14.6 m into the lane); all 4 passes blocked by passing cars | #249 |
| 300,-200 | 9205 | 3019 | 107.7 | 6459 | (377.1,-152.9) | stuck behind parked car 1353 (pushed 14.6 m into the lane); all 4 passes blocked by passing cars | #249 |
| 300,-200 | 10252 | 3039 | 90.2 | 5413 | (369.2,-148.0) | stuck behind parked car 1353 (pushed 14.6 m into the lane); all 4 passes blocked by passing cars | #249 |
| 300,-200 | 11305 | 3006 | 72.7 | 4361 | (361.2,-143.2) | stuck behind parked car 1353 (pushed 14.6 m into the lane); all 4 passes blocked by passing cars | #249 |
| 300,-200 | 19211 | 3020 | 107.4 | 6444 | (376.4,-152.4) | stuck behind parked car 1353 (pushed 14.6 m into the lane); all 4 passes blocked by passing cars | #249 |
| 300,-200 | 19800 | 3026 | 97.5 | 5850 | (368.4,-147.6) | stuck behind parked car 1353 (pushed 14.6 m into the lane); all 4 passes blocked by passing cars | #249 |
| 300,-200 | 20848 | 3014 | 79.9 | 4796 | (360.5,-142.8) | stuck behind parked car 1353 (pushed 14.6 m into the lane); all 4 passes blocked by passing cars | #249 |
| -100,300 | 13436 | 3009 | 69.0 | 4143 | (-65.1,286.5) | stuck behind car 591 (player left it); passes blocked by the other lane's detours around 591 and people | #249 |
| -100,300 | 16683 | 3004 | 143.7 | 8621 | (-5.6,258.8) | stranded 7.4 m off its path (> kMaxDetourOffset); never rejoins | #250 |
| -100,300 | 26111 | 3030 | 79.6 | 4775 | (-64.6,286.3) | stuck behind car 591 (player left it); passes blocked by the other lane's detours around 591 and people | #249 |
| -100,300 | 27166 | 3013 | 62.0 | 3721 | (-73.5,289.0) | stuck behind car 591 (player left it); passes blocked by the other lane's detours around 591 and people | #249 |
| -100,300 | 31729 | 3028 | 71.2 (to run end) | 4270 | (-75.6,287.2) | on a detour around car 591; people at a crossing stand in its sweep | #242 |
| -100,300 | 31993 | 3030 | 66.8 (to run end) | 4006 | (-56.0,283.5) | queue behind car 3028's detour region | #242 |
| -100,300 | 32037 | 3013 | 66.0 (to run end) | 3962 | (-63.0,285.8) | queue behind car 3028's detour region | #242 |
| -100,300 | 32076 | 3029 | 65.4 (to run end) | 3923 | (-70.0,288.0) | queue behind car 3028's detour region | #242 |
| -100,300 | 32113 | 3034 | 64.8 (to run end) | 3886 | (-77.1,289.7) | queue behind car 3028's detour region | #242 |
| -100,300 | 32147 | 3025 | 64.2 (to run end) | 3852 | (-84.5,290.2) | queue behind car 3028's detour region | #242 |
| 150,300 | 13942 | 3025 | 70.3 | 4220 | (140.8,170.9) | held at junction z82: rule 2 way filled by car 30 the player left (43%), busy junction (48%) | #246 |
| 150,300 | 14528 | 3020 | 102.5 | 6153 | (142.0,254.7) | stuck behind parked car 28 (nudged 0.2 m); passes blocked by other detours and cars | #249 |
| 250,0 | 11787 | 3032 | 98.3 | 5898 | (203.8,31.9) | queue behind stranded 3033; passes rejected: zone, back-up | #246 |
| 250,0 | 11871 | 3033 | 232.2 | 13930 | (198.8,10.2) | stranded (off path) just before a junction; every rejoin is rejected: zone | #246 |
| 250,0 | 11872 | 3003 | 245.2 | 14710 | (200.8,17.6) | waits behind stranded 3033 while held at junction z86; a held car never plans a detour | #246 |
| 250,0 | 18307 | 3002 | 96.9 | 5816 | (202.5,24.7) | queue behind stranded 3033; passes rejected: zone, back-up | #246 |
| -600,100 | 2399 | 3033 | 142.8 | 8569 | (-641.1,80.5) | held at z1429 (rule 2) by the stuck queue behind cars 548/550 the player left near the zone | #246 |
| -600,100 | 3196 | 3002 | 81.6 | 4894 | (-642.4,73.3) | held at z1429 (rule 2) by the stuck queue behind cars 548/550 the player left near the zone | #246 |
| -600,100 | 4088 | 3039 | 61.9 | 3713 | (-615.8,154.7) | stranded against the building at (-614,155) (off path or turned 66-78 deg) | #260 |
| -600,100 | 4148 | 3019 | 60.9 | 3655 | (-622.9,156.6) | queued or held behind a car stranded at the (-614,155) building | #260 |
| -600,100 | 4192 | 3001 | 61.2 | 3674 | (-643.0,138.4) | queued or held behind a car stranded at the (-614,155) building | #260 |
| -600,100 | 4306 | 3017 | 203.1 | 12185 | (-609.7,111.3) | stuck behind car 548 (player left it) near zone z1429; passes rejected: zone, back-up | #246 |
| -600,100 | 4750 | 3027 | 211.6 | 12694 | (-616.3,110.4) | stranded (off path) near zone z1429; every rejoin is rejected: zone | #246 |
| -600,100 | 7186 | 3015 | 137.5 | 8252 | (-617.4,107.2) | stuck behind car 548 (player left it) near zone z1429; passes rejected: zone, back-up | #246 |
| -600,100 | 11154 | 3002 | 90.1 | 5408 | (-641.1,80.5) | held at z1429 (rule 2) by the stuck queue behind cars 548/550 the player left near the zone | #246 |
| -600,100 | 11233 | 3026 | 72.8 | 4368 | (-642.4,73.3) | held at z1429 (rule 2) by the stuck queue behind cars 548/550 the player left near the zone | #246 |
| -600,100 | 15470 | 3013 | 181.4 | 10882 | (-622.9,156.6) | queued or held behind a car stranded at the (-614,155) building | #260 |
| -600,100 | 15636 | 3001 | 90.4 | 5424 | (-609.8,124.5) | held at a junction (rule 1) by a stuck AI car | #252 |
| -600,100 | 16566 | 3022 | 227.2 | 13635 | (-628.7,155.9) | queued or held behind a car stranded at the (-614,155) building | #260 |
| -600,100 | 16576 | 3035 | 63.8 | 3825 | (-635.7,152.7) | queued or held behind a car stranded at the (-614,155) building | #260 |
| -600,100 | 16784 | 3017 | 70.8 | 4249 | (-607.5,128.0) | behind parked car 547 at its own spot at the mouth of z1371; a 0.3 m pass is rejected: zone | #246 |
| -600,100 | 17085 | 3023 | 81.3 | 4877 | (-615.8,155.4) | stranded against the building at (-614,155) (off path or turned 66-78 deg) | #260 |
| -600,100 | 20073 | 3011 | 135.5 | 8128 | (-642.9,138.4) | queued or held behind a car stranded at the (-614,155) building | #260 |
| -600,100 | 21503 | 3017 | 130.6 | 7835 | (-607.9,136.9) | held at a junction (rule 1) by a stuck AI car | #252 |
| -600,100 | 21549 | 3012 | 240.8 (to run end) | 14450 | (-607.5,129.6) | queue behind 3017, held at z1371 by stuck 3013 (later by car 548 the player left) | #252 |
| -600,100 | 21972 | 3023 | 72.2 | 4332 | (-616.0,155.4) | stranded against the building at (-614,155) (off path or turned 66-78 deg) | #260 |
| -600,100 | 22439 | 3030 | 226.0 (to run end) | 13560 | (-607.5,122.2) | queue behind 3017, held at z1371 by stuck 3013 (later by car 548 the player left) | #252 |
| -600,100 | 26356 | 3013 | 105.3 | 6321 | (-620.3,156.3) | queued or held behind a car stranded at the (-614,155) building | #260 |
| -600,100 | 26357 | 3023 | 160.7 (to run end) | 9642 | (-617.1,155.8) | stranded against the building at (-614,155) (off path or turned 66-78 deg) | #260 |
| -600,100 | 31688 | 3017 | 71.8 (to run end) | 4311 | (-608.4,136.7) | held at z1371 (rule 2) by car 548 the player left past the zone | #246 |
| -620,150 | 644 | 3020 | 89.0 | 5343 | (-615.8,154.7) | stranded against the building at (-614,155); every rejoin is rejected: zone | #260 |
| -620,150 | 1114 | 3022 | 81.5 | 4887 | (-642.9,138.4) | held or queued behind cars stranded or pressed on the (-614,155) building | #260 |
| -620,150 | 1411 | 3032 | 76.8 | 4609 | (-644.8,131.3) | held or queued behind cars stranded or pressed on the (-614,155) building | #260 |
| -620,150 | 7381 | 3011 | 105.6 | 6338 | (-607.9,136.6) | held or queued behind cars stranded or pressed on the (-614,155) building | #260 |
| -620,150 | 8920 | 3033 | 90.9 | 5454 | (-643.0,138.4) | held or queued behind cars stranded or pressed on the (-614,155) building | #260 |
| -620,150 | 21579 | 3025 | 95.2 | 5709 | (-622.1,156.5) | held or queued behind cars stranded or pressed on the (-614,155) building | #260 |
| -620,150 | 21654 | 3020 | 72.3 | 4340 | (-642.9,138.4) | held or queued behind cars stranded or pressed on the (-614,155) building | #260 |
| -620,150 | 21863 | 3036 | 96.2 | 5774 | (-617.2,157.7) | stranded against the building at (-614,155); every rejoin is rejected: zone | #260 |
| -620,150 | 22736 | 3001 | 61.1 | 3665 | (-607.9,136.9) | held at z1371 (rule 1) by stuck AI car 3025 | #252 |
| -620,150 | 26529 | 3029 | 62.7 | 3763 | (-607.9,136.9) | held or queued behind cars stranded or pressed on the (-614,155) building | #260 |
| -620,150 | 31619 | 3014 | 73.0 (to run end) | 4380 | (-614.7,330.8) | AI cars 3010 and 3014 knot near (-614,329), queues on both sides (to run end) | #264 |
| -620,150 | 31720 | 3001 | 71.3 (to run end) | 4279 | (-609.6,320.0) | AI cars 3010 and 3014 knot near (-614,329), queues on both sides (to run end) | #264 |
| -620,150 | 31740 | 3009 | 71.0 (to run end) | 4259 | (-616.5,337.9) | AI cars 3010 and 3014 knot near (-614,329), queues on both sides (to run end) | #264 |
| -620,150 | 31793 | 3025 | 70.1 (to run end) | 4206 | (-607.8,312.9) | AI cars 3010 and 3014 knot near (-614,329), queues on both sides (to run end) | #264 |
| -620,150 | 31823 | 3034 | 69.6 (to run end) | 4176 | (-618.3,345.0) | AI cars 3010 and 3014 knot near (-614,329), queues on both sides (to run end) | #264 |
| -620,150 | 31863 | 3002 | 68.9 (to run end) | 4136 | (-606.0,305.8) | AI cars 3010 and 3014 knot near (-614,329), queues on both sides (to run end) | #264 |
| -620,150 | 31903 | 3029 | 68.3 (to run end) | 4096 | (-620.1,352.0) | AI cars 3010 and 3014 knot near (-614,329), queues on both sides (to run end) | #264 |
| -620,150 | 31931 | 3023 | 67.8 (to run end) | 4068 | (-604.2,298.8) | AI cars 3010 and 3014 knot near (-614,329), queues on both sides (to run end) | #264 |

## Ranked by stand-seconds

1. #260: 2737 s (23%), 27 stands, longest 227 s, runs -500,100, -600,100, -620,150.
2. #264: 2215 s (19%), 21 stands, longest 182 s, runs -620,150, 100,-300.
3. #246: 2182 s (18%), 17 stands, longest 245 s, runs -600,100, 150,300, 250,0, 400,100.
4. #249: 1995 s (17%), 25 stands, longest 108 s, runs -100,300, -500,100, 100,-300, 150,300, 300,-200.
5. #242: 1458 s (12%), 10 stands, longest 283 s, runs -100,300, -500,100.
6. #252: 1214 s (10%), 10 stands, longest 241 s, runs -600,100, -620,150, 100,-300, 400,100.
7. #250: 144 s (1%), 1 stands, longest 144 s, runs -100,300.
8. #243: 0 s. No long stand comes from a right-side pass.

No stand needed a new issue. Every one fits an open M5 issue.

## Recommended fix order

1. #260: the biggest share, and it sits at one bend. Cars that scrape the building at (-614,155) strand there, and they also fill junction z1371, so one local fix clears three runs.
2. #246: the zone rule blocks passes and rejoins near a junction, and a held car never plans a detour. It also makes most of the stuck cars that #252 then lets hold a junction.
3. #242: a true deadlock. A car on a detour and a pedestrian who waits at a crossing wait for each other until the run ends (263 s), and the frozen detour blocks three more cars for 248 to 283 s.
4. #252: a small change in the junction rules (a stuck car does not hold rule 1). It also breaks the circular wait at 100,-300. Do it right after #246, because the two interact.
5. #264: 19% of the time, but from only two knots. It needs a new rule to untie a knot with queues behind it, so it takes more design.
6. #249: spread over five runs, and each stand ends by itself (longest 108 s). A right-of-way rule for a stuck car is the hardest change.
7. #250 (one stand, 144 s) and #243 (none) can wait.
