function [forceBody, momentBody, airData] = aerodynamicLoads(velocityAirBody, bodyRate, ...
    surfaceDeflection, parameters)
%AERODYNAMICLOADS Wing, tail and fuselage loads with a smooth blend into post-stall flat-plate
%   behavior. surfaceDeflection = [aileron; elevator; rudder] in radians.
coefficients = parameters.wing.coefficients;
airspeed = norm(velocityAirBody);
dynamicPressure = 0.5 * parameters.environment.airDensity_kgpm3 * airspeed^2;
if airspeed > 1e-6
    angleOfAttack = atan2(velocityAirBody(3), velocityAirBody(1));
    sideslip = asin(max(-1, min(1, velocityAirBody(2) / airspeed)));
else
    angleOfAttack = 0;
    sideslip = 0;
end

span = parameters.wing.span_m;
chord = parameters.wing.meanChord_m;
rateNormalizer = 2 * max(airspeed, parameters.wing.minimumAirspeedForRateTerms_mps);
rollRateHat = bodyRate(1) * span / rateNormalizer;
pitchRateHat = bodyRate(2) * chord / rateNormalizer;
yawRateHat = bodyRate(3) * span / rateNormalizer;
aileron = surfaceDeflection(1);
elevator = surfaceDeflection(2);
rudder = surfaceDeflection(3);

belowStall = exp(-parameters.wing.stallBlendSharpness * ...
    (angleOfAttack - parameters.wing.stallAngle_rad));
aboveNegativeStall = exp(parameters.wing.stallBlendSharpness * ...
    (angleOfAttack + parameters.wing.stallAngle_rad));
stallBlend = (1 + belowStall + aboveNegativeStall) / ((1 + belowStall) * (1 + aboveNegativeStall));
attachedLift = coefficients.liftAtZeroAlpha + coefficients.liftSlope * angleOfAttack;
flatPlateLift = 2 * sign(angleOfAttack) * sin(angleOfAttack)^2 * cos(angleOfAttack);
liftCoefficient = (1 - stallBlend) * attachedLift + stallBlend * flatPlateLift ...
    + coefficients.liftPitchRate * pitchRateHat + coefficients.liftElevator * elevator;

attachedDrag = coefficients.parasiteDrag + attachedLift^2 / ...
    (pi * parameters.wing.oswaldEfficiency * parameters.derived.aspectRatio);
flatPlateDrag = coefficients.parasiteDrag + 2 * sin(angleOfAttack)^2;
dragCoefficient = (1 - stallBlend) * attachedDrag + stallBlend * flatPlateDrag;

pitchCoefficient = (1 - stallBlend) * ...
    (coefficients.pitchAtZeroAlpha + coefficients.pitchSlope * angleOfAttack) ...
    + stallBlend * parameters.wing.flatPlatePitchSlope * sin(angleOfAttack) ...
    + coefficients.pitchPitchRate * pitchRateHat + coefficients.pitchElevator * elevator;
sideCoefficient = coefficients.sideSideslip * sideslip + ...
    coefficients.sideRollRate * rollRateHat + coefficients.sideYawRate * yawRateHat ...
    + coefficients.sideAileron * aileron + coefficients.sideRudder * rudder;
rollCoefficient = coefficients.rollSideslip * sideslip + ...
    coefficients.rollRollRate * rollRateHat + coefficients.rollYawRate * yawRateHat ...
    + coefficients.rollAileron * aileron + coefficients.rollRudder * rudder;
yawCoefficient = coefficients.yawSideslip * sideslip + coefficients.yawRollRate * rollRateHat + ...
    coefficients.yawYawRate * yawRateHat ...
    + coefficients.yawAileron * aileron + coefficients.yawRudder * rudder;

loadScale = dynamicPressure * parameters.wing.area_m2 * parameters.wing.coefficientScale;
cosAlpha = cos(angleOfAttack);
sinAlpha = sin(angleOfAttack);
wingForce = loadScale * [-dragCoefficient * cosAlpha + liftCoefficient * sinAlpha;
                          sideCoefficient;
                         -dragCoefficient * sinAlpha - liftCoefficient * cosAlpha];
fuselageForce = -0.5 * parameters.environment.airDensity_kgpm3 * ...
    parameters.vehicle.fuselageDragArea_m2 * airspeed * velocityAirBody;
forceBody = wingForce + fuselageForce;
cgOffset = parameters.vehicle.centerOfGravityOffsetBody_m;
momentAboutCenterOfGravity = -[cgOffset(2)*wingForce(3) - cgOffset(3)*wingForce(2);
                               cgOffset(3)*wingForce(1) - cgOffset(1)*wingForce(3);
                               cgOffset(1)*wingForce(2) - cgOffset(2)*wingForce(1)];
momentBody = loadScale * [span * rollCoefficient;
    chord * pitchCoefficient;
    span * yawCoefficient] + momentAboutCenterOfGravity;

airData.airspeed_mps = airspeed;
airData.angleOfAttack_rad = angleOfAttack;
airData.sideslip_rad = sideslip;
airData.dynamicPressure_Pa = dynamicPressure;
end

