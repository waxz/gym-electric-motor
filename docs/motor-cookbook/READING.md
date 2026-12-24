# Reading list

**Status of each entry.** *Checked*: opened or found online in this session (2026-12-24), or read in this project
(PACE notes). *From memory*: standard references not re-checked here; verify the details before citing.

## Tools and code
- **gym-electric-motor (GEM).** P. Balakrishna, G. Book, W. Kirchgässner, M. Schenke, A. Traue, O. Wallscheid,
  *gym-electric-motor (GEM): A Python toolbox for the simulation of electric drive systems*, JOSS 6(58):2498, 2021,
  [doi:10.21105/joss.02498](https://doi.org/10.21105/joss.02498). Code: [upb-lea/gym-electric-motor](https://github.com/upb-lea/gym-electric-motor),
  fork [waxz/gym-electric-motor](https://github.com/waxz/gym-electric-motor) (identical to upstream at b474daf). RL
  paper: [arXiv:1910.09434](https://arxiv.org/abs/1910.09434); control paper: [IEEE 10239044](https://ieeexplore.ieee.org/document/10239044). *Checked.*
- **MuJoCo `dcmotor` actuator.** Technical note [dcmotor.pdf](https://mujoco.readthedocs.io/en/latest/_static/dcmotor.pdf):
  stateless and stateful DC motor, current and voltage limits, gearing, cogging, LuGre friction, thermal state. Tested
  in MuJoCo 4.1.0 in chapter 18. *Checked.*
- **Isaac Lab actuators.** [Actuator concepts](https://isaac-sim.github.io/IsaacLab/main/source/concepts/actuators.html);
  `DCMotor`, `DelayedPDActuator`, `ActuatorNetLSTM` source in `IsaacLab/source/isaaclab/isaaclab/actuators/`. *Checked.*

## Actuators and sim-to-real
- **PACE.** F. Bjelonic, F. Tischhauser, M. Hutter, *Towards bridging the gap: Systematic sim-to-real transfer for
  diverse legged robots*, IJRR, [arXiv:2509.06342](https://arxiv.org/abs/2509.06342). Notes: `docs/pace_reading_note.md` (robot_world, not published). *Checked.*
- J. Tan et al., *Sim-to-Real: Learning Agile Locomotion For Quadruped Robots*, RSS 2018,
  [arXiv:1804.10332](https://arxiv.org/abs/1804.10332). DC motor model with back-EMF; nonlinear torque-current. *Checked (search).*
- Y. Tao et al., *Extending the Speed Limit of Quadrupedal Locomotion via Refined Actuator Modeling and Adaptive
  Command Scheduling*, RA-L 2026, [arXiv:2609.13289](https://arxiv.org/abs/2609.13289). Keeps $`v_d`$ in the voltage
  limit; 9.4 → 12.4 m/s in simulation, 13.2 m/s on a treadmill. *Checked (abstract and equations).* Chapter 9
  reproduces the qualitative point on another motor.
- V. Kovalev et al., *Achieving Precise and Reliable Locomotion with Differentiable Simulation-Based System
  Identification*, IROS 2025, [arXiv:2508.04696](https://arxiv.org/abs/2508.04696). MJX fit of armature, frictionloss,
  damping. *Checked.*
- R. Grandia et al., *Design and Control of a Bipedal Robotic Character*, [arXiv:2501.05204](https://arxiv.org/abs/2501.05204).
  Bench-identified actuators, friction, backlash randomization. *Checked (search).*
- Disney's Olaf work, [arXiv:2512.16705](https://arxiv.org/abs/2512.16705): a thermal actuator model in simulation,
  temperatures as policy input. *Seen in search results only.*
- *Sim-to-Real Transfer of Compliant Bipedal Locomotion on Torque Sensor-Less Gear-Driven Humanoid*,
  [arXiv:2204.03897](https://arxiv.org/abs/2204.03897). Few-parameter models of high-ratio gear actuators. *Seen in search results only.*
- J. Hwangbo et al., *Learning agile and dynamic motor skills for legged robots*, Science Robotics 2019. The actuator
  network for ANYmal's SEAs. *From memory.*

## Commercial motor datasheets (read 2026-12-24; used in chapter 3)
- maxon EC 45 flat 70 W, catalog page 299 (March 2021): [EN-21-299.pdf](https://www.maxongroup.com/medias/sys_master/root/8882563186718/EN-21-299.pdf). *Checked.*
- CubeMars AK80-9 KV100: [product page](https://www.cubemars.com/goods.php?id=982). *Checked.* (V3.0 has other values.)
- MyActuator RMD-X V2 Series Product Manual: [PDF](https://cdn.robotshop.com/media/M/Mya/RBC-Mya-19/pdf/RMD-X%20V2%20Series%20Product%20Manual.pdf). *Checked.*
- Unitree GO-M8010-6: [product page](https://unitree.com/go1/motor) and manual v1.2 (2022.09). *Checked.*
- Tytan hip drive: PACE Table 2 and the single-drive data in `pace.zip`. *Checked (chapter 19).*

## Measured baselines and FOC simulators (searched 2026-12-24/25; used in chapter 23)
- T.-H. Hsieh, S. H. Yeon, H. Herr, *Energy Efficiency and Performance Evaluation of an Exterior-Rotor Brushless DC
  Motor and Drive System across the Full Operating Range*, Actuators 12(8):318, 2023, [doi:10.3390/act12080318](https://doi.org/10.3390/act12080318);
  data [thhsieh/U8-Kv100-Dyno-Data](https://github.com/thhsieh/U8-Kv100-Dyno-Data). *Checked (paper and data).*
- U. H. Lee, C.-W. Pan, E. J. Rouse, *Empirical Characterization of a High-performance Exterior-rotor Type Brushless
  DC Motor and Drive*, IEEE ([par.nsf.gov/servlets/purl/10297861](https://par.nsf.gov/servlets/purl/10297861)). *Checked.*
- motulator, Aalto University: [github.com/Aalto-Electric-Drives/motulator](https://github.com/Aalto-Electric-Drives/motulator),
  IEMDC 2023 [doi:10.1109/IEMDC55163.2023.10238938](https://doi.org/10.1109/IEMDC55163.2023.10238938). *Checked (repository and docs).*
- Brno dual three-phase PMSM measurements: [Zenodo 13889418](https://zenodo.org/records/13889418). *Checked (record page).*
- LEA Paderborn datasets on Kaggle: [electric-motor-temperature](https://www.kaggle.com/datasets/wkirgsn/electric-motor-temperature),
  [system-identification-of-an-electric-motor](https://www.kaggle.com/datasets/hankelea/system-identification-of-an-electric-motor). *Found; not downloaded (login).*
- Inverter nonlinearity and saturation: [doi:10.3390/machines14091041](https://doi.org/10.3390/machines14091041),
  [MDPI Electronics 15(12):2722](https://www.mdpi.com/2079-9292/15/12/2722), [arXiv:2607.25739](https://arxiv.org/pdf/2607.25739),
  [arXiv:2607.08528](https://arxiv.org/pdf/2607.08528), [IEEE 9782438](https://ieeexplore.ieee.org/document/9782438/). *Seen in search results only.*

## Motors, drives and control (textbooks)
- R. Krishnan, *Electric Motor Drives: Modeling, Analysis, and Control*, Prentice Hall 2001. *From memory.*
- N. Mohan, *Electric Drives: An Integrative Approach*, and *Advanced Electric Drives*. *From memory.*
- A. Hughes, B. Drury, *Electric Motors and Drives*, Newnes. Beginner-friendly. *From memory.*
- D. G. Holmes, T. A. Lipo, *Pulse Width Modulation for Power Converters*, Wiley-IEEE 2003. *From memory.*
- J. Pyrhönen, T. Jokinen, V. Hrabovcová, *Design of Rotating Electrical Machines*, Wiley. *From memory.*
- J. R. Hendershot, T. J. E. Miller, *Design of Brushless Permanent-Magnet Machines*. *From memory.*
- K. J. Åström, R. M. Murray, *Feedback Systems*, Princeton (free online). *From memory.*

## Robot actuators
- S. Seok et al., *Design principles for energy-efficient legged locomotion and implementation on the MIT Cheetah
  robot*, IEEE/ASME T-Mech 2015. *From memory.*
- P. M. Wensing et al., *Proprioceptive actuator design in the MIT Cheetah: impact mitigation and high-bandwidth
  physical interaction for dynamic legged robots*, IEEE T-RO 2017. The QDD reference. *From memory.*
- B. Katz, J. Di Carlo, S. Kim, *Mini Cheetah*, ICRA 2019. *From memory.*
- G. A. Pratt, M. M. Williamson, *Series elastic actuators*, IROS 1995. *From memory.*
- M. Hutter et al., *ANYmal – a highly mobile and dynamic quadrupedal robot*, IROS 2016 (ANYdrive SEA). *From memory.*
- C. Canudas de Wit et al., *A new model for control of systems with friction* (LuGre), IEEE TAC 1995. *From memory.*
- B. Armstrong-Hélouvry, P. Dupont, C. Canudas de Wit, *A survey of models, analysis tools and compensation methods
  for the control of machines with friction*, Automatica 1994. *From memory.*
- J. Rodríguez et al., *Predictive current control of a voltage source inverter*, IEEE TIE 2007 (FCS-MPC). *From memory.*
