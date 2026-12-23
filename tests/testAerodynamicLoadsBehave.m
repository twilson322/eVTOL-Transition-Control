function testAerodynamicLoadsBehave()
%Symmetric flight has no lateral loads, small-angle lift slope matches the coefficient, zero
%airspeed gives zero load.
parameters = evtol.deriveParameters(evtol.defaultParameters());
airspeed = 25;
alpha = deg2rad(2);
[force, moment, airData] = evtol.model.aerodynamicLoads(airspeed * [cos(alpha);
    0;
    sin(alpha)], zeros(3, 1), zeros(3, 1), parameters);
assert(abs(force(2)) < 1e-9 && abs(moment(1)) < 1e-9 && abs(moment(3)) < 1e-9, ...
    'symmetric flight produced lateral loads');
assert(abs(airData.angleOfAttack_rad - alpha) < 1e-12);

dynamicPressureArea = 0.5 * parameters.environment.airDensity_kgpm3 * airspeed^2 * ...
    parameters.wing.area_m2;
deltaAlpha = 1e-4;
lift = @(angleOfAttack) liftForce(airspeed, angleOfAttack, parameters);
numericalSlope = (lift(alpha + deltaAlpha) - lift(alpha - deltaAlpha)) / (2 * deltaAlpha) / ...
    dynamicPressureArea;
assert(abs(numericalSlope - parameters.wing.coefficients.liftSlope) / ...
    parameters.wing.coefficients.liftSlope < 0.02, 'lift slope mismatch');

[force, moment] = evtol.model.aerodynamicLoads(zeros(3, 1), [0.3;
    0.2;
    0.1], [0.1;
    0.1;
    0.1], parameters);
assert(norm(force) < 1e-12 && norm(moment) < 1e-12, 'loads at zero airspeed must vanish');
end

function lift = liftForce(airspeed, alpha, parameters)
force = evtol.model.aerodynamicLoads(airspeed * [cos(alpha);
    0;
    sin(alpha)], zeros(3, 1), zeros(3, 1), parameters);
lift = -force(3) * cos(alpha) + force(1) * sin(alpha);
end
