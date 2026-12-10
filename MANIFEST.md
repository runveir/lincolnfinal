## Directory structure

```text
LINCOLN_RAL_RESEARCH_HANDOFF/
├── README.md
├── TECHNICAL_README.md
├── MANIFEST.md
├── social_navigation_evaluation_methodology.md
├── TIAGo_Simulation_Setup_Guide.pdf
├── models/
│   ├── 3step_gp_export/
│   ├── Basic_GP_Baseline/
│   └── segment-based/
└── trajectory_logger/
    ├── launch/
    ├── resource/
    ├── test/
    ├── trajectory_logger/
    ├── package.xml
    ├── setup.cfg
    └── setup.py
```

## Complete packaged file inventory

The final ZIP itself is excluded because including its own bytes would be circular.
`MANIFEST.md` is excluded from its own self-referential SHA-256 hash; its size is listed here.

| Relative path | Size (bytes) | SHA-256 |
|---|---:|---|
| `README.md` | 9039 | `1f92305886d57e1bf4204daa72703edbfa91ee7f0a5c896465a5c639404ae117` |
| `TECHNICAL_README.md` | 12126 | `706a55ce1605ceee809d29f2c54d1167125286c2766b04adfb8f9603ddafe416` |
| `social_navigation_evaluation_methodology.md` | 35488 | `fe24f74ab610a2a59254c40113cb0c98c387019475a694d5cd626468ee2939bd` |
| `TIAGo_Simulation_Setup_Guide.pdf` | 714859 | `603cf2360ecebee286d83a467d00627a9868c4813f717551864e99ed00272d5e` |
| `models/3step_gp_export/3step_gp/README.md` | 5155 | `67c93e325637242f4090d92074a9a09e3a3393761255a61ecf5ad99e02599833` |
| `models/3step_gp_export/3step_gp/example.py` | 582 | `72859c0e89f39ac54e49df01cd1978ff16dcb748ded534fb1a8fb88c4da95dab` |
| `models/3step_gp_export/3step_gp/gp_model.pkl` | 302839797 | `500833c5b6d7c9a3bab20f65ff69318ac8766013da87a03006bed3e4d244c1b4` |
| `models/3step_gp_export/3step_gp/inference.py` | 6039 | `55e40f4c138b21989e4583d4106e02dd14f69de99d7b8fb115e88f28e1ebcc37` |
| `models/3step_gp_export/3step_gp/model_config.json` | 17373 | `b6249eb4f37f8d5b82147e2bad461a020f7ad362a5f4db43ac3522f5b411d824` |
| `models/3step_gp_export/3step_gp/preprocessing.pkl` | 3125 | `d3da5fdaf5d87147c2242c4cee66e72f6f644681b6435e5696b1b44dac1d3122` |
| `models/3step_gp_export/3step_gp/requirements.txt` | 72 | `4ab8a86e7cf8349d72972c5904da5f331ca5ef74639a7b0f3058561a00a8fa17` |
| `models/3step_gp_export/3step_gp/test_inference.py` | 2927 | `5466d9ca799a648cd8063ca46fc9042bcbaa4247a3d7f57ae678b8f17fea9857` |
| `models/3step_gp_export/3step_gp/test_reference.npz` | 871512 | `fb41ef4261bc9164c8192663144faa4464cf405b3745fd61ff18ecefa82e3ac4` |
| `models/3step_gp_export/3step_gp/validation.json` | 12186 | `5fa28b4ed3b8f87ffd46d69f64c46e597217862c33e5af2e2d36768abc51c942` |
| `models/Basic_GP_Baseline/README.md` | 4759 | `113bba4c0f4141a9fb104759ab983746d36bb75a42f602cbd99f9e5f9e9b9089` |
| `models/Basic_GP_Baseline/gp_model.pkl` | 31952456 | `1088858b0f2f0ecb32af59207cefc9d4c96ec3b585c568c95f5c02f566ceb05e` |
| `models/Basic_GP_Baseline/model_config.json` | 3057 | `6c9d8d31cc92a3a1ce69ad12d713dd9babd0099603f94689279c7cb82c1e04dd` |
| `models/Basic_GP_Baseline/preprocessing.pkl` | 1697 | `b68f8d4c3738ba9a761460eb028cb36cddbcc1fc64c15828f74e0c6cd610a7c4` |
| `models/Basic_GP_Baseline/test_reference.npz` | 59520 | `080e52a0528420bb6121abe527209e549765b3311a983b727b6a00442a759278` |
| `models/Basic_GP_Baseline/validation.json` | 934 | `cdf969897d93926262be97f34ca62be221695c22596d45327b8296566ce03689` |
| `models/segment-based/gptask3codefinal_gp/README.md` | 4638 | `54b78a5b1c36b0e4c536c3008ae55b211c49eeb9713dae2acb52afec1647ec2e` |
| `models/segment-based/gptask3codefinal_gp/gp_model.pkl` | 4304666 | `0845356d130396125c70b259d42766daf042c08c316776f5c91f4f76c2170479` |
| `models/segment-based/gptask3codefinal_gp/inference.py` | 5233 | `3edb6945cfa448d3e48e37aaa9321db6272b9d1f7811995962a2a94ec37f65e4` |
| `models/segment-based/gptask3codefinal_gp/model_config.json` | 2484 | `389062e4ec8b14af4d1b7e6ac7db400aebc58a22877cf859dff372caa6296905` |
| `models/segment-based/gptask3codefinal_gp/preprocessing.pkl` | 1092 | `ac3738289f7c85cb90c849c1f5774dc9d3d8a5200cc4785ba3d91078b3a25efe` |
| `models/segment-based/gptask3codefinal_gp/requirements.txt` | 101 | `65a308ac99747e5d6b8d3b3c8327d2ed3df63f238ad792ad009712c625b8cb84` |
| `models/segment-based/gptask3codefinal_gp/test_reference.npz` | 13829 | `7b8f22a613742210f85498286b5606b1e4c1613c695ecdb65105c67cca10a1e6` |
| `models/segment-based/gptask3codefinal_gp/tests/test_inference.py` | 2329 | `39260a0e2a021fb8effd7aacacd9d2f0dd292a931d74985cec2c1c69ecb508ce` |
| `models/segment-based/gptask3codefinal_gp/validation.json` | 2247 | `b343964dc9d551a61c5051faad5a2a1a6d089641bb8fd0ddb0cb9adafa8d479b` |
| `trajectory_logger/launch/ground_truth_frames.launch.py` | 791 | `57fb167ee09ec53e3001869245d981a02e1792c0644f68d23270261fa3e67db3` |
| `trajectory_logger/package.xml` | 797 | `2c04b513d912457412a753233c29297904a65cf4a1e22c938ca8ed248fb8465b` |
| `trajectory_logger/resource/trajectory_logger` | 0 | `e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855` |
| `trajectory_logger/setup.cfg` | 103 | `f81f01039b76924910558b28e43402ddfb308f17ac3671b95c0d3a343edc5d4e` |
| `trajectory_logger/setup.py` | 971 | `afb599eae3a3726292008f141721e3384a6c83586559ec7390a02048fbf5fe34` |
| `trajectory_logger/test/test_trajectory_evaluator.py` | 17285 | `8a6ec5f96a9f376bc887ca413185dbfe100d93137fdfacc4250589cb7ac5d33c` |
| `trajectory_logger/test/test_trajectory_logger.py` | 7093 | `3a94f97b99fbe29672b8890d3e4690dc6b3e47db9570ee8f543178f5479ed3b8` |
| `trajectory_logger/trajectory_logger/__init__.py` | 0 | `e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855` |
| `trajectory_logger/trajectory_logger/trajectory_evaluator.py` | 73728 | `1420c5e072dfa38f44a3265c59d70840d02a0b7f1e960cb49231017208355def` |
| `trajectory_logger/trajectory_logger/trajectory_logger.py` | 72288 | `2df71440efa794177568e5542e5dc0ff70c606a7890f09c7eeb1d94eeab7d738` |
| `MANIFEST.md` | 8262 | `SELF-REFERENTIAL HASH OMITTED` |

## Provenance

- `models/3step_gp_export/`: authoritative model directory as discovered in the handoff root.
- `models/Basic_GP_Baseline/`: authoritative model directory as discovered in the handoff root.
- `models/segment-based/`: authoritative model directory as discovered in the handoff root.
- `trajectory_logger/`: source package discovered in the handoff root; ROS 2 package metadata and tests are included.
- `social_navigation_evaluation_methodology.md`: original methodology document discovered in the handoff root.
- `TIAGo_Simulation_Setup_Guide.pdf`: existing simulation setup guide preserved in the handoff package.
- `README.md`, `TECHNICAL_README.md`, and this manifest: handoff-created documentation.

## Existing validation evidence

- 3-step model `validation.json` reports export parity with `passed=true` and zero reported mean/variance differences.
- Segment-based model `validation.json` reports export parity with `passed=true` and zero reported mean/variance differences.
- Baseline model `validation.json` reports train/test metrics but no export-parity block.
- Pytest source tests exist for trajectory logger and evaluator behavior. A pytest node cache exists, but no complete pass/fail execution log is packaged.
- No package build, lint, live ROS/Gazebo, full experiment, or physical robot evidence was independently verified during handoff preparation.

## Known limitations and exclusions

- Python caches, pytest cache, bytecode, build artifacts and the unrelated root image `Figure_1.png` are excluded from the archive.
- The baseline GP has no standalone inference source or dependency file in this handoff.
- The archive does not establish runtime compatibility of GPy checkpoints with the target environment.
- No live logger/evaluator, collision, human-tracking, or GP uncertainty integration was verified.
- The TIAGo-Lite launch configuration assumes Gazebo entity-state polling and a `tiago_lite` model name.
- Original PAL Robotics TIAGo compatibility is unverified and is explicitly documented as requiring adaptation and testing.
- SPARC is implemented but the selected upstream source is not pinned to an immutable commit.
- AQ and RB are project-proposed metrics, not established published indices.
