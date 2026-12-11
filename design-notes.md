# Design and verification notes

The models use negative unity feedback. For a loop transfer function $L(s)=C(s)G(s)$, the closed-loop reference-to-output transfer function is $T(s)=L(s)/(1+L(s))$.

## Case 1. Root-locus design

For proportional control with gain $K$, the characteristic polynomial is $s^2+2s+10K$. Where the roots are complex, their real part is $-1$. The target pair $-2\pm j2\sqrt{3}$ gives the characteristic polynomial $s^2+4s+16$.

The submitted script uses the loop transfer function

$$
L_1(s)=\frac{1.92s+16}{s(s+2)}, \qquad
T_1(s)=\frac{1.92s+16}{s^2+3.92s+16}.
$$

This gives poles $-1.960\pm j3.4869$. The implemented controller is the ideal PD $C_1(s)=0.192s+1.6$, which contributes a zero and no finite controller pole. Within that ideal model, direct coefficient matching gives $C_1(s)=0.2s+1.6$ for exact placement. The submitted model and its original MATLAB plots use $0.192$.

The plant alone has an integrator and an unbounded unit-step response. The MATLAB screenshots show the open-loop plant and the compensated system under unity feedback. The repository script additionally computes the $K=1$ proportional closed-loop baseline, whose poles are $-1\pm j3$.

## Case 2. Phase-lead design

The plant has an integrator and $\lim_{s\to 0}sG_2(s)=1$. This sets the baseline gain $K=4$ to obtain $K_v=4\,\mathrm{s}^{-1}$. The compensated controller and loop are

$$
C_2(s)=\frac{17.3s+32.9}{s+8.3}, \qquad
L_2(s)=\frac{17.3s+32.9}{0.1s^4+1.93s^3+10.13s^2+8.3s}.
$$

The controller zero is at about $-1.902$ and its pole is at $-8.3$. The margins are computed on the open-loop transfer functions.

| Metric | Gain-only loop $4G_2$ | Compensated loop $C_2G_2$ |
| --- | ---: | ---: |
| Phase margin | 17.71° | 45.29° |
| Gain margin | 8.79 dB | 16.89 dB |
| Gain crossover frequency | 1.861 rad/s | 2.321 rad/s |
| Phase crossover frequency | 3.162 rad/s | 8.183 rad/s |

The baseline phase margin here is the value shown by the original Bode plot and reproduced from the coefficients. The compensated loop uses the rounded controller coefficients, giving

$$
K_v=\lim_{s\to 0}sL_2(s)=\frac{32.9}{8.3}\approx3.964\,\mathrm{s}^{-1}, \qquad
e_{\mathrm{ss}}=\frac{1}{K_v}\approx0.2523.
$$

The unit-ramp response is simulated over 20 seconds with a 0.01-second step. The final error agrees with the analytical limit.

## References

- [University of Michigan CTMS guide to lead and lag compensators](https://ctms.engin.umich.edu/CTMS/?aux=Extras_Leadlag)
- [MathWorks documentation for frequency-domain margins](https://www.mathworks.com/help/control/ref/dynamicsystem.margin.html)
- [MathWorks documentation for time-domain simulation with lsim](https://www.mathworks.com/help/control/ref/dynamicsystem.lsim.html)
