function testHoverHoldClosedLoop()
%Five seconds of hover with sensor noise stays within 0.2 m and 2 degrees.
p = setupWithSchedule();
p.simulation.duration_s = 5;
p = evtol.deriveParameters(p);
result = evtol.sim.simulateMission(p, p);
assert(~result.crashed, 'hover crashed');
assert(result.metrics.maximumAltitudeDeviation_m < 0.2, 'altitude deviation %.3f m', result.metrics.maximumAltitudeDeviation_m);
assert(max(max(abs(result.log.euler_rad(:, 1:2)))) < deg2rad(2), 'attitude excursion too large');
end
