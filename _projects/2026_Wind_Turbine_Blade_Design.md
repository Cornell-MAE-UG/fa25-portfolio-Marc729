---
layout: project
title: Wind Turbine Blade Design
description: MAE 4272 | Fall 2026 | Cornell University
image: /assets/images/wind-turbine/blade-cad.png
show_header_image: false
show_technologies: false
permalink: /projects/wind-turbine-blade-design/
---

<div class="wind-turbine-project" markdown="1">

## Project Overview
<hr class="section-divider">

The blade design project was presented as an open ended design challenge. The main goal of this challenge was to design a turbine blade which would maximize the efficiency of a small scale, three blade wind turbine when subjected to multiple constraints. This project involved intersecting general design principles with aerodynamic theories.

### Explicit Design Constraints

- The blade must have a maximum length of $$L_{\max}=6\ \text{in}$$, measured from root to tip.
- The blade must be compatible with the standard hub piece provided, $$R_{\text{hub}}=1\ \text{in}$$.
- The wind turbine must be designed to operate at a fixed rotational speed below $$2000\ \text{RPM}$$.
- The wind velocity distribution of the operating environment is described by the Weibull probability distribution, where $$k=5$$ and $$c=5\ \text{m/s}$$

$$
p(U)=\frac{k}{c}
\left(\frac{U}{c}\right)^{k-1}
\exp\left[-\left(\frac{U}{c}\right)^k\right]
$$

### Implicit Design Constraints

- The maximum tensile stress experienced by the blade must remain below the tensile strength of the material, $$\sigma_{\text{tensile,max}}=38\ \text{MPa}$$.
- The maximum flexural stress experienced by the blade must remain below the flexural strength of the material, $$\sigma_{\text{flexural,max}}=55\text{–}58\ \text{MPa}$$.
- The maximum torque produced by the turbine during operation must not exceed the range of the magnetic particle brake, $$\tau_{\text{max}}=3.5\ \text{N}\cdot\text{cm}$$.

<figure class="blade-figure blade-photo">
<a href="{{ '/assets/images/wind-turbine/wind-tunnel-updated.jpeg' | relative_url }}" aria-label="View full size manufactured three blade turbine in the wind tunnel"><img src="{{ '/assets/images/wind-turbine/wind-tunnel-updated.jpeg' | relative_url }}" alt="Manufactured three blade turbine in the wind tunnel" loading="lazy"></a>
<figcaption>Manufactured turbine and wind tunnel setup</figcaption>
</figure>

## Design Process
<hr class="section-divider">

### Blade Length and Rotational Speed

While blade efficiency does not necessarily depend on blade length, a longer blade is able to extract more power from wind flow. Thus, the length was set to the maximum allowable length of 6 inches. The next step was deciding upon the fixed angular velocity the turbine would be operating at. This was approached by selecting an angular velocity which would result in a favorable tip speed ratio (TSR), defined by

$$
\lambda=\frac{\Omega R}{U_\infty}
$$

Using the most probable free stream velocity of 4.782 m/s, the fixed rotational speed was chosen as 1500 RPM, resulting in a TSR of approximately 5.84.

### Airfoil Selection and Pitch Distribution

The cross sectional profile of the blade was chosen based on airfoil theory. In general, the tangential component of lift acts in the direction of rotation, while it acts in the opposite direction for that of drag. Thus, the chosen airfoil should prioritize high lift to drag ratios in low Reynolds number operating conditions. Based on this, the SG6043 airfoil was chosen, which features a lift to drag ratio of approximately 38 at an angle of attack (AOA) of 8°.

To maximize the blade efficiency, each cross section of the blade should experience the same optimal angle of attack. Assuming a constant axial induction factor of 1/3 (corresponding to the Betz limit), the pitch distribution leading to a constant angle of attack of 8° along the blade was calculated.

<details class="blade-derivation" markdown="1">
<summary>Pitch Distribution Derivation</summary>


The relationship between the angle of attack $$\alpha$$, inflow angle $$\phi$$, and pitch angle $$\theta$$ can be found using the following equations for each cross section $$i$$.

$$
U_{\text{wind},i}=U_\infty(1-a_i)
$$

$$
U_{\text{rot},i}=\Omega r_i
$$

$$
\phi_i=
\tan^{-1}
\left(
\frac{U_{\text{wind},i}}{U_{\text{rot},i}}
\right)
$$

$$
\phi_i=
\tan^{-1}
\left[
\frac{U_\infty(1-a_i)}{\Omega r_i}
\right]
$$

$$
\alpha_i=\phi_i-\theta_i
$$

$$
\boxed{\theta_i=\phi_i-\alpha_i}
$$

</details>

### Chord Distribution

The last step of the design process was constructing the chord distribution. This was done through Blade Element Theory (BET) and Blade Momentum Theory (BMT). By equating the elemental thrust force obtained from both theories, the chord length which would induce an axial induction factor of 1/3 was determined.

<details class="blade-derivation" markdown="1">
<summary>Chord Distribution Derivation</summary>


#### Blade Element Theory

Following BET, the blade is discretized into infinitesimal cross sectional elements treated as independent planar airfoils. Assuming constant properties within each element, the aerodynamic forces acting on each element are calculated and then resolved into tangential and axial components.

$$
U_{\text{eff},i}=
\sqrt{U_{\text{wind},i}^2+U_{\text{rot},i}^2}
$$

$$
dL_i=
\frac{1}{2}\rho U_{\text{eff},i}^{2}
c_iC_{L,i}\,dr_i
$$

$$
dD_i=
\frac{1}{2}\rho U_{\text{eff},i}^{2}
c_iC_{D,i}\,dr_i
$$

$$
dF_{Q,i}=
dL_i\sin\phi_i-dD_i\cos\phi_i
$$

$$
dF_{T,i}^{\text{BET}}=
dL_i\cos\phi_i+dD_i\sin\phi_i
$$

#### Blade Momentum Theory

Following BMT, the turbine is modeled as an ideal actuator disk. The area swept by the rotor is discretized into infinitesimal concentric annular elements. By applying the principles of conservation of mass and applying the momentum form of Newton's second law, the axial force produced by each element can be found (each annular element represents cross sections from three blades).

$$
U_d=U_\infty(1-a)
$$

$$
U_w=U_\infty(1-2a)
$$

$$
dA_i=2\pi r_i\,dr_i
$$

$$
d\dot{m}_i=\rho U_d\,dA_i
$$

$$
dF_{T,\text{annulus},i}=
d\dot{m}_i(U_\infty-U_w)
$$

$$
dF_{T,i}^{\text{BMT}}=
\frac{1}{3}
\left[
4\pi\rho U_\infty^2
a(1-a)r_i\,dr_i
\right]
$$

To calculate the chord distribution of the blade, the elemental thrust force equations produced from BET and BMT are equated to each other and solved for the chord length using an axial induction factor of 1/3. This produces the chord distribution which would induce such an axial induction factor.

$$
\boxed{
dF_{T,i}^{\text{BET}}=
dF_{T,i}^{\text{BMT}}
}
$$

</details>

<figure class="blade-figure">
<div class="blade-plot-scroll" tabindex="0" role="region" aria-label="Blade pitch and chord distributions along the span, scroll horizontally on small screens"><a href="{{ '/assets/images/wind-turbine/chord-and-pitch-distribution.png' | relative_url }}" aria-label="View full size blade pitch and chord distributions along the span"><img src="{{ '/assets/images/wind-turbine/chord-and-pitch-distribution.png' | relative_url }}" alt="Blade pitch and chord distributions along the span" loading="lazy"></a></div>
<figcaption>Blade pitch and chord distribution</figcaption>
</figure>

### CAD and Engineering Model

These characteristics were used to define the blade geometry at certain locations along its span. The blade cross section was then sketched in Fusion 360 at these locations, and a loft was used to create the blade model. Once the geometry of the blade was fully defined, it was checked against the explicit and implicit design constraints. This was done through a computational model based on BET with finite elements which simulated the aerodynamic forces, torque, power output, and stresses experienced by the blade under various operating conditions.

<figure class="blade-figure blade-cad">
<a href="{{ '/assets/images/wind-turbine/blade-cad.png' | relative_url }}" aria-label="View full size blade cad model"><img src="{{ '/assets/images/wind-turbine/blade-cad.png' | relative_url }}" alt="Blade CAD model" loading="lazy"></a>
<figcaption>Blade CAD model</figcaption>
</figure>

<details class="blade-derivation" markdown="1">
<summary>Engineering Model Description</summary>

Through the same BET process outlined above, the total torque produced by the turbine was found by summing the torque produced by each element across all three blades.

$$
Q_{\text{tot}}(\Omega)=B\sum_{i=1}^{N}r_i\Delta F_{Q,i}
$$

When this sum is zero, the blade is operating at its theoretical free spin angular velocity. This was found by numerically solving for the root of the residual defined by

$$
R(\Omega)=Q_{\text{tot}}(\Omega)=0
$$

The operational range of the turbine was then defined from zero to its theoretical free spin angular velocity.

A sweep was then conducted by simulating the turbine at increments of 100 RPM throughout its operational range. At each angular velocity, the turbine torque, in plane and out of plane blade bending moments, and axial tensile loads were calculated. Using cantilever beam theory and an assumed rectangular cross sectional geometry, the resulting bending and axial stresses were calculated at each blade cross section.

Based on the Weibull distribution, a realistic range of wind velocities falls between 2 and 7 m/s. Sweeps were conducted at different wind velocities to determine the maximum torque and maximum stresses experienced by the turbine.

<figure class="blade-figure">
<div class="blade-plot-scroll" tabindex="0" role="region" aria-label="Simulated turbine torque versus rotational speed at various wind velocities, scroll horizontally on small screens"><a href="{{ '/assets/images/wind-turbine/turbine-torque-sweep.png' | relative_url }}" aria-label="View full size simulated turbine torque versus rotational speed at various wind velocities"><img src="{{ '/assets/images/wind-turbine/turbine-torque-sweep.png' | relative_url }}" alt="Simulated turbine torque versus rotational speed at various wind velocities" loading="lazy"></a></div>
<figcaption>Simulated Turbine Torque vs. Rotational Speed at Various Wind Velocities</figcaption>
</figure>

</details>

## Testing and Results
<hr class="section-divider">

The blades were 3D printed and tested in a wind tunnel at wind velocities of 4.0, 4.6, 5.0, and 5.5 m/s. At each of these wind velocities, the torque applied by the torque brake was incrementally increased until the blade stalled.

The measured torque and angular velocities were used to calculate the power output, power coefficient, and TSR.

$$
P=\tau\Omega
$$

$$
C_P=\frac{P}{\frac{1}{2}\rho AU_\infty^3}
$$

$$
\lambda=\frac{\Omega R}{U_\infty}
$$

<figure class="blade-figure">
<div class="blade-plot-scroll" tabindex="0" role="region" aria-label="Experimental only power output versus angular velocity and tip speed ratio, scroll horizontally on small screens"><a href="{{ '/assets/images/wind-turbine/experimental-power.png' | relative_url }}" aria-label="View full size experimental only power output versus angular velocity and tip speed ratio"><img src="{{ '/assets/images/wind-turbine/experimental-power.png' | relative_url }}" alt="Experimental only power output versus angular velocity and tip speed ratio" loading="lazy"></a></div>
<figcaption>Experimental Power Output vs. Angular Velocity and Tip Speed Ratio</figcaption>
</figure>

<figure class="blade-figure">
<div class="blade-plot-scroll" tabindex="0" role="region" aria-label="Experimental only power coefficient versus angular velocity and tip speed ratio, scroll horizontally on small screens"><a href="{{ '/assets/images/wind-turbine/experimental-power-coefficient.png' | relative_url }}" aria-label="View full size experimental only power coefficient versus angular velocity and tip speed ratio"><img src="{{ '/assets/images/wind-turbine/experimental-power-coefficient.png' | relative_url }}" alt="Experimental only power coefficient versus angular velocity and tip speed ratio" loading="lazy"></a></div>
<figcaption>Experimental Power Coefficient vs. Angular Velocity and Tip Speed Ratio</figcaption>
</figure>

<figure class="blade-figure">
<div class="blade-plot-scroll" tabindex="0" role="region" aria-label="Experimental only tip speed ratio versus rotational speed, scroll horizontally on small screens"><a href="{{ '/assets/images/wind-turbine/experimental-tip-speed-ratio.png' | relative_url }}" aria-label="View full size experimental only tip speed ratio versus rotational speed"><img src="{{ '/assets/images/wind-turbine/experimental-tip-speed-ratio.png' | relative_url }}" alt="Experimental only tip speed ratio versus rotational speed" loading="lazy"></a></div>
<figcaption>Experimental Tip Speed Ratio vs. Rotational Speed</figcaption>
</figure>

During the experiment, the blade successfully met the project's structural requirements, as no blade or setup failure was observed during testing. The maximum measured rotational speeds were all approximately 8 to 12% below the theoretical free spin speeds, showing relatively good agreement with the computational model. However, measured power output was significantly lower than the model predicted, with the maximum being 0.65 W compared to the predicted 6.4 W.

Taking a closer look at the performance of the designed blade, the highest measured power outputs occurred near the design parameters, particularly for the 4.6 m/s wind speed (as expected since this was the closest to the wind speed designed for). Taking a look at the TSR range for the blades, the blades generally performed within the optimal TSR range of 6 to 10 throughout operation.

## My Contribution
<hr class="section-divider">

I was primarily responsible for developing the Python code used to calculate the design parameters of the blade (pitch distribution and chord length). I also worked on developing and implementing the engineering model used to simulate the theoretical performance of the blade under various operating conditions. Additionally, I contributed to modeling the blade geometry in Fusion 360.

</div>
