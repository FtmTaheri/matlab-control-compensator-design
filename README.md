# Classical Control Compensator Design in MATLAB

Two continuous-time, unity-feedback design exercises. The first uses root locus to place closed-loop poles near a target pair. The second uses a phase-lead network to improve frequency-domain stability margins and verifies the unit-ramp tracking error.

## Results at a glance

| Design check | Target | Result from the implemented model |
| --- | --- | --- |
| Case 1. Closed-loop poles | $-2 \pm j2\sqrt{3}$ | $-1.960 \pm j3.487$ |
| Case 2. Phase margin | $45^\circ$ | $45.29^\circ$, up from $17.71^\circ$ with gain-only control |
| Case 2. Gain margin | Greater than $8\,\mathrm{dB}$ | $16.89\,\mathrm{dB}$, up from $8.79\,\mathrm{dB}$ |
| Case 2. Velocity error constant $K_v$ | $4\,\mathrm{s}^{-1}$ | $3.964\,\mathrm{s}^{-1}$ |
| Case 2. Unit-ramp steady-state error | $1/K_v$ | $0.2523$ by analysis and simulation |

The table uses the coefficients from the original MATLAB script. The pole placement and $K_v$ rows give the numerical deviations from their exact design targets. The figures below are the original MATLAB screenshots from the project report.

## Case 1. Root locus and transient response

The plant is $G_1(s)=10/[s(s+2)]$. The controller used in the original implementation is the ideal PD form $C_1(s)=0.192s+1.6$. Its zero shifts the root locus so the closed-loop poles at the chosen design gain lie close to the desired pair.

| Root locus with proportional gain only | Root locus with the ideal PD controller |
| --- | --- |
| ![MATLAB Figure 1 showing the root locus without compensation](figures/root-locus-uncompensated.webp) | ![MATLAB Figure 2 showing the root locus with the ideal PD controller](figures/root-locus-compensated.webp) |

The root-locus cursor capture shows a nearby point at gain 1.04. The achieved poles in the results table use unity gain, as in the submitted closed-loop step simulation. [MATLAB root-locus cursor screenshot](figures/root-locus-cursor.webp)

The open-loop step grows without bound. The compensated response with unity feedback approaches one after a damped transient.

| Open-loop plant response | Compensated closed-loop response |
| --- | --- |
| ![MATLAB Figure 3 showing the growing open-loop step response](figures/step-response-open-loop.webp) | ![MATLAB Figure 4 showing the compensated closed-loop step response](figures/step-response-closed-loop.webp) |

## Case 2. Phase-lead design and ramp tracking

The plant is $G_2(s)=1/[s(0.1s+1)(s+1)]$. The baseline uses proportional gain $K=4$. The phase-lead controller is $C_2(s)=(17.3s+32.9)/(s+8.3)$.

| Bode plot with proportional gain $K=4$ | Bode plot with the phase-lead network |
| --- | --- |
| ![MATLAB Figure 5 showing 17.7 degrees of phase margin and 8.79 dB of gain margin](figures/bode-uncompensated.webp) | ![MATLAB Figure 6 showing 45.3 degrees of phase margin and 16.9 dB of gain margin](figures/bode-compensated.webp) |

The ramp check applies $r(t)=t$ to the compensated closed loop and plots $e(t)=r(t)-y(t)$. The error approaches $0.2523$, consistent with $1/K_v$.

![MATLAB Figure 7 showing the unit-ramp tracking error settling near 0.2523](figures/ramp-error.webp)

## Run in MATLAB

MATLAB and Control System Toolbox are required. Open the repository folder in MATLAB and run `control` from the Command Window. The script opens four figures and prints the pole locations, margins, velocity error constant, and final simulated ramp error.

[MATLAB script](control.m) · [Design calculations and verification notes](design-notes.md)
