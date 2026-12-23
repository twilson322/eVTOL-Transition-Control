function gustNed = updateTurbulence(gustNed, airspeed, stepSize, p)
%UPDATETURBULENCE First-order Gauss-Markov gusts per axis with Dryden-style correlation time L/V.
intensity = p.environment.turbulenceIntensity_mps;
if intensity <= 0
    gustNed = zeros(3, 1);
    return
end
correlationTime = p.environment.turbulenceScaleLength_m / max(airspeed, 1.0);
decay = exp(-stepSize / correlationTime);
gustNed = decay * gustNed + intensity * sqrt(1 - decay^2) * randn(3, 1);
end
