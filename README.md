# Motion Planner

### Build
```bash
cmake -DCMAKE_BUILD_TYPE=Release -B build -S .
cmake --build build --config Release -j8
```

### Unit Test
```
ctest
```

### Benchmark
```
./MotionPlannerBenchmarks
```