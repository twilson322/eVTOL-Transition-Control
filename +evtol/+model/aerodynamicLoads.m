function [forceBody, momentBody, airData] = aerodynamicLoads(velocityAirBody, bodyRate, surfaceDeflection, p)
%AERODYNAMICLOADS Wing, tail and fuselage loads with a smooth blend into post-stall flat-plate behavior.
%   surfaceDeflection = [aileron; elevator; rudder] in radians.
c = p.wing.coefficients;
airspeed = norm(velocityAirBody);
dynamicPressure = 0.5 * p.environment.airDensity_kgpm3 * airspeed^2;
if airspeed > 1e-6
    angleOfAttack = atan2(velocityAirBody(3), velocityAirBody(1));
    sideslip = asin(max(-1, min(1, velocityAirBody(2) / airspeed)));
else
    angleOfAttack = 0;
    sideslip = 0;
end

span = p.wing.span_m;
chord = p.wing.meanChord_m;
rateNormalizer = 2 * max(airspeed, p.wing.minimumAirspeedForRateTerms_mps);
rollRateHat = bodyRate(1) * span / rateNormalizer;
pitchRateHat = bodyRate(2) * chord / rateNormalizer;
yawRateHat = bodyRate(3) * span / rateNormalizer;
aileron = surfaceDeflection(1);
elevator = surfaceDeflection(2);
rudder = surfaceDeflection(3);

belowStall = exp(-p.wing.stallBlendSharpness * (angleOfAttack - p.wing.stallAngle_rad));
aboveNegativeStall = exp(p.wing.stallBlendSharpness * (angleOfAttack + p.wing.stallAngle_rad));
stallBlend = (1 + belowStall + aboveNegativeStall) / ((1 + belowStall) * (1 + aboveNegativeStall));
attachedLift = c.liftAtZeroAlpha + c.liftSlope * angleOfAttack;
flatPlateLift = 2 * sign(angleOfAttack) * sin(angleOfAttack)^2 * cos(angleOfAttack);
liftCoefficient = (1 - stallBlend) * attachedLift + stallBlend * flatPlateLift ...
    + c.liftPitchRate * pitchRateHat + c.liftElevator * elevator;

attachedDrag = c.parasiteDrag + attachedLift^2 / (pi * p.wing.oswaldEfficiency * p.derived.aspectRatio);
flatPlateDrag = c.parasiteDrag + 2 * sin(angleOfAttack)^2;
dragCoefficient = (1 - stallBlend) * attachedDrag + stallBlend * flatPlateDrag;

pitchCoefficient = (1 - stallBlend) * (c.pitchAtZeroAlpha + c.pitchSlope * angleOfAttack) ...
    + stallBlend * p.wing.flatPlatePitchSlope * sin(angleOfAttack) ...
    + c.pitchPitchRate * pitchRateHat + c.pitchElevator * elevator;
sideCoefficient = c.sideSideslip * sideslip + c.sideRollRate * rollRateHat + c.sideYawRate * yawRateHat ...
    + c.sideAileron * aileron + c.sideRudder * rudder;
rollCoefficient = c.rollSideslip * sideslip + c.rollRollRate * rollRateHat + c.rollYawRate * yawRateHat ...
    + c.rollAileron * aileron + c.rollRudder * rudder;
yawCoefficient = c.yawSideslip * sideslip + c.yawRollRate * rollRateHat + c.yawYawRate * yawRateHat ...
    + c.yawAileron * aileron + c.yawRudder * rudder;

loadScale = dynamicPressure * p.wing.area_m2 * p.wing.coefficientScale;
cosAlpha = cos(angleOfAttack);
sinAlpha = sin(angleOfAttack);
wingForce = loadScale * [-dragCoefficient * cosAlpha + liftCoefficient * sinAlpha;
                          sideCoefficient;
                         -dragCoefficient * sinAlpha - liftCoefficient * cosAlpha];
fuselageForce = -0.5 * p.environment.airDensity_kgpm3 * p.vehicle.fuselageDragArea_m2 * airspeed * velocityAirBody;
forceBody = wingForce + fuselageForce;
cgOffset = p.vehicle.centerOfGravityOffsetBody_m;
momentAboutCenterOfGravity = -[cgOffset(2)*wingForce(3) - cgOffset(3)*wingForce(2);
                               cgOffset(3)*wingForce(1) - cgOffset(1)*wingForce(3);
                               cgOffset(1)*wingForce(2) - cgOffset(2)*wingForce(1)];
momentBody = loadScale * [span * rollCoefficient; chord * pitchCoefficient; span * yawCoefficient] + momentAboutCenterOfGravity;

airData.airspeed_mps = airspeed;
airData.angleOfAttack_rad = angleOfAttack;
airData.sideslip_rad = sideslip;
airData.dynamicPressure_Pa = dynamicPressure;
end

