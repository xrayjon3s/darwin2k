// first focus on path completion

if (fpc(metric[0] > 0.9) < 0.5) {
  weights[0] = fpc(metric[0] > 0.9);
  if (fpc(metric[1] > 0.03) < 0.5) weights[1] = 1;
  if (fpc(metric[2] < 500) < 0.2) weights[2] = 40;
  if (fpc(metric[3] == 0.0) < 0.5) weights[3] = 1;
  return random(weights);
} else if (fpc(metric[3] == 0.0) < 0.5) {
  return metric[3];
}

if (fpc(metric[1] > 0.03) < 0.5) weights[1] = 1;
if (fpc(metric[2] < 500) < 0.2) weights[2] = 1;

weights[3] = fpc(metric[1] > 0.3) == 1;

return random(weights);


