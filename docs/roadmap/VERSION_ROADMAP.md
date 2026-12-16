# Dynamoryta Version Roadmap

| 버전 | 목표 | 상태 |
|---|---|---|
| **v0.1.0** | Sandbox 호환 2D 커널, 3D 도형 및 내부 GJK/EPA/Contact3D, 패키징 기반 | 완료 |
| **v0.2.0** | Axiontela v0.3.0 연동, 2D/3D RigidBody·Collider·Material, Dynamic AABB Tree Broad Phase, 2D/3D Narrow Phase, Persistent Manifold, Sequential Impulse + Split Impulse Solver, `PhysicsWorld2D/3D`, Query, Events | 완료 |
| **v0.3.0** | Axiontela `JobSystem`/`TaskGraph` 기반 병렬 물리 파이프라인, Parallel Broad/Narrow Phase, Physics Island & Parallel Island Solver, Small Island Batching, Deferred CommandBuffer, Parallel Batch Query, 0/1/2/4/8/16 워커 결정론 검증, ASan 검증 | 완료 |
| **v0.4.0** | Advanced Collision — Continuous Collision Detection (CCD), TOI, Swept Collision, 정적 메시 BVH 고도화 | 계획 |
| **v0.5.0** | Constraint & Joint — Fixed, Distance, Spring, Revolute/Hinge, Prismatic/Slider, Ball-Socket, 6DOF, Limit/Motor, Vehicle 기반 | 계획 |
| **v0.6.0** | Character Physics — 2D/3D Capsule Character Controller, Slope/Step Handling, Moving Platform, One-way Platform | 계획 |
| **v0.7.0** | Advanced Dynamics — Particle, Rope, Cloth, Soft Body (PBD / XPBD) | 계획 |
| **v0.8.0** | Determinism, Snapshot & Rollback — 전체 Physics State / Contact Cache 스냅샷, 복원, 상태 해시, 선택적 Serivexa 어댑터 | 계획 |
| **v0.9.0** | SIMD & Advanced Performance — SSE4.1/AVX2/NEON 배치 솔버, 대형 Island 내부 Constraint Graph Coloring | 계획 |
| **v0.10.0** | Platform & Native Interoperability — C ABI, Opaque Handle, Nova/C#/Rust/Python FFI, Windows/Linux ARM64 | 계획 |
| **v1.0.0** | Stable Release — 전체 API/ABI 안정화, 크로스 플랫폼 CI/CD 및 장기 유지보수 체계 | 계획 |
