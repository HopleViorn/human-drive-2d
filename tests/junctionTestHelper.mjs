export function addSignalsToAllFourWayJunctions(scenario, opts = {}) {
  if (!scenario || !scenario.junctions) return scenario;
  const lights = scenario.trafficLights ? scenario.trafficLights : [];
  const stopBack = opts.stopBack !== undefined ? opts.stopBack : 1.8;

  for (let i = 0; i < scenario.junctions.length; i++) {
    const j = scenario.junctions[i];
    if (!j.legs || j.legs.length !== 4) continue;
    if (lights.some((l) => Math.hypot(l.x - j.x, l.y - j.y) <= 3.0)) continue;

    const ewLegs = j.legs.filter((leg) => Math.abs(leg.dirX) >= Math.abs(leg.dirY));
    const nsLegs = j.legs.filter((leg) => Math.abs(leg.dirY) > Math.abs(leg.dirX));
    if (ewLegs.length === 0 || nsLegs.length === 0) continue;

    const ewHalf = Math.max(...ewLegs.map((l) => l.halfRoad));
    const nsHalf = Math.max(...nsLegs.map((l) => l.halfRoad));
    const ewLanesPerDir = Math.max(...ewLegs.map((l) => l.lanesPerDir || 1));
    const nsLanesPerDir = Math.max(...nsLegs.map((l) => l.lanesPerDir || 1));

    const approaches = j.legs.map((leg) => {
      const axis = Math.abs(leg.dirX) >= Math.abs(leg.dirY) ? 'ew' : 'ns';
      const nx = -leg.dirX;
      const ny = -leg.dirY;
      const rx = -ny;
      const ry = nx;
      const crossHalf = axis === 'ew' ? nsHalf : ewHalf;
      const stopDist = crossHalf + stopBack;
      const halfWidth = leg.halfRoad * 0.5;
      return {
        x: j.x + leg.dirX * stopDist + rx * halfWidth,
        y: j.y + leg.dirY * stopDist + ry * halfWidth,
        nx,
        ny,
        halfWidth,
        axis,
      };
    });

    const phaseOffset = opts.zeroPhaseOffset
      ? 0.0
      : (Math.round(j.x / 100) * 2.6 + Math.round(j.y / 96) * 4.0) % 18.0;

    lights.push({
      x: j.x,
      y: j.y,
      ewHalfRoad: ewHalf,
      nsHalfRoad: nsHalf,
      ewLanesPerDir,
      nsLanesPerDir,
      phaseOffset,
      label: `J_AUTO_${i}`,
      approaches,
    });
  }

  scenario.trafficLights = lights;
  return scenario;
}
