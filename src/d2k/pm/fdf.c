if (metric[0] > 1 && metric[1] < 10) return 1;
else if (metric[2] < 2) {
  if (metric[3] > 10) return 0;
  else return 1;
}

return 0;
