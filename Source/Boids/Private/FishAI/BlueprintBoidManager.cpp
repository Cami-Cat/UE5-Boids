#include "FishAI/BlueprintBoidManager.h"
#include "Kismet/KismetSystemLibrary.h"

AInteractableBoidManager::AInteractableBoidManager()
{
    PrimaryActorTick.bCanEverTick = true;
}

// When we register our fish, we need to store a new boid based on the species data input.
void AInteractableBoidManager::RegisterFish(AActor* FishActor, UBoidSpeciesData* SpeciesData)
{
    // If none of the above are valid, or we've already reached the maximum number of boids that we can manage at once, return and skip adding this boid.
    if (!FishActor || !SpeciesData || ManagedFish.Num() >= MaximumBoids) return;

    // If we already exist as a registered fish, we do not want to be instantiated twice. This will cause issues.
    for (auto* Data : ManagedFish) {
        if (Data->OwnerActor == FishActor) return;
    }

    // Now we can create a new boid object and register all of the data below. Any new additions to the data need to be added to this registry or be left null.
    UBoidComponentData* NewBoid = NewObject<UBoidComponentData>(this);
    NewBoid->OwnerActor = FishActor;
    NewBoid->SpeciesData = SpeciesData;
    NewBoid->RuntimeData.Location = FishActor->GetActorLocation();
    FVector RandomSpawnForward = FishActor->GetActorForwardVector();
    RandomSpawnForward = (RandomSpawnForward + (FMath::VRand() * 0.2f)).GetSafeNormal();

    NewBoid->RuntimeData.Velocity = RandomSpawnForward * SpeciesData->DefaultSpeed;
    NewBoid->RuntimeData.CurrentSpeed = SpeciesData->DefaultSpeed;
    NewBoid->RuntimeData.MaxSpeed = SpeciesData->MaxSpeed;
    NewBoid->RuntimeData.CurrentState = EBoidState::Active;
    NewBoid->RuntimeData.LastWanderTarget = FMath::VRand();
    NewBoid->RuntimeData.CurrentSpeed = SpeciesData->DefaultSpeed;
    NewBoid->RuntimeData.MaxSpeed = SpeciesData->MaxSpeed;
    NewBoid->IndividualSpeedScale = FMath::FRandRange(0.85f, 1.15f); 
    NewBoid->RuntimeData.CurrentState = EBoidState::Active;
    NewBoid->RuntimeData.CurrentRotation = FishActor->GetActorRotation();
    NewBoid->RuntimeData.SmoothHeading = FishActor->GetActorForwardVector();

    ManagedFish.Add(NewBoid);
}

void AInteractableBoidManager::UnregisterFish(AActor* FishActor)
{
    // If this fish doesn't exist, we cannot remove it.
    if (!FishActor) return;
    // Now we iterate over every fish in our managed fish array/
    for (int32 i = ManagedFish.Num() - 1; i >= 0; --i) {
        // We check each fish and check for whether it has no data.
        // If it has no data, remove it. We don't want a fish with no data.
        UBoidComponentData* BoidData = ManagedFish[i];
        if (!BoidData) {
            ManagedFish.RemoveAt(i);
            continue;
        }

        // Otherwise, if the fish has our actor as it's owner. We can finally remove it.
        if (BoidData->OwnerActor == FishActor) {
            // We'll ensure that the removed fish is correctly updated into an inactive state. So that we do not try to mess with it during the game tick.
            BoidData->RuntimeData.CurrentState = EBoidState::Inactive;
            // We then completely remove the owner actor from this data.
            BoidData->OwnerActor = nullptr;
            // And remove the managed fish.
            ManagedFish.RemoveAt(i);
            break;
        }
    }
}

// We alter the fish's state to control which fish are controlled in our simulation.
// Inactive fish do clog up our ManagedFish array, so make sure that inactive fish are correctly remade as active when returned or unregistered upon death.
void AInteractableBoidManager::SetFishState(AActor* FishActor, EBoidState NewState) {
    for (auto* Data : ManagedFish) {
        if (Data->OwnerActor == FishActor) {
            Data->RuntimeData.CurrentState = NewState;
            break;
        }
    }
}

// We can change how the fish swims at runtime. We can force it to use a new target or alter it's speed (if there's bait, or perhaps it was slowed by something. Maybe there's a Fishnanza event!)
void AInteractableBoidManager::UpdateFishRuntimeStats(AActor* FishActor, float NewSpeed, float NewMaxSpeed, FVector NewTarget, bool bUseTarget) {
    for (auto* Data : ManagedFish) {
        if (Data->OwnerActor == FishActor) {
            Data->RuntimeData.CurrentSpeed = NewSpeed;
            Data->RuntimeData.MaxSpeed = NewMaxSpeed;
            Data->RuntimeData.IndividualTarget = NewTarget;
            Data->RuntimeData.bHasCustomTarget = bUseTarget;
            break;
        }
    }
}

// Find a random point within our simulation bounds. This is defined by BoxExtents and our SimulationCenter.
FVector AInteractableBoidManager::GetRandomPointInBounds() const {
    return FVector(
        FMath::FRandRange(SimulationCenter.X - BoxExtents.X, SimulationCenter.X + BoxExtents.X),
        FMath::FRandRange(SimulationCenter.Y - BoxExtents.Y, SimulationCenter.Y + BoxExtents.Y),
        FMath::FRandRange(SimulationCenter.Z - BoxExtents.Z, SimulationCenter.Z + BoxExtents.Z)
    );
}

// We can update our active fish based on our boid simulation that runs as a sub-tick.
void AInteractableBoidManager::Tick(float DeltaTime) {
    Super::Tick(DeltaTime);

    // We store the number of fish, and check for whether there are any. If there aren't, we can't perform the simulation at all and so we can return.
    int32 TotalFish = ManagedFish.Num();
    if (TotalFish == 0) return;

    // We'll filter for active fish based on their EBoidState.
    TArray<UBoidComponentData*> ActiveBoids;
    ActiveBoids.Reserve(TotalFish);
    for (auto* Boid : ManagedFish) {
        if (Boid && Boid->RuntimeData.CurrentState == EBoidState::Active) {
            ActiveBoids.Add(Boid);
        }
    }

    // If there are no active fish, we can return. There's nothing to run.
    if (ActiveBoids.Num() == 0) return;

    // We now process our physics simulation.
    if (bUseSubstepping) {
        // Add our delta time to our accumulator
        Accumulator += DeltaTime;
        // And store the current substep count.
        int32 SubstepCount = 0;
        // Should the accumulator be larger than the substep time and substep count be shorter than the maximum amount allowed per frame, run our simulation.
        // Lower our accumulator by our substep time and increment our substep count.
        while (Accumulator >= SubstepTime && SubstepCount < MaxSubstepsPerFrame) {
            SimulateBoids(SubstepTime, ActiveBoids);
            Accumulator -= SubstepTime;
            SubstepCount++;
        }
        // Should our accumulator be much greater than 2x our substep time, reset it.
        if (Accumulator > SubstepTime * 2.0f) Accumulator = 0.0f;
    }
    else {
        // If we don't want to use substepping at all, we can just simulate based on delta-time. This is for when the game runs at a fixed 60 fps.
        SimulateBoids(DeltaTime, ActiveBoids);
    }

    // We want to change how our fish rotate and look based on this new simulation.
    for (auto* CurrentBoid : ActiveBoids) {
        AActor* FishActor = CurrentBoid->OwnerActor;
        if (!FishActor) continue;

        // We get our velocity and species.
        FVector Velocity = CurrentBoid->RuntimeData.Velocity;
        UBoidSpeciesData* Species = CurrentBoid->SpeciesData;

        // If we're barely moving at all, we can just ignore rotations and continue on to the next fish.
        if (Velocity.IsNearlyZero(15.0f)) {
            FishActor->SetActorLocation(CurrentBoid->RuntimeData.Location, false, nullptr, ETeleportType::TeleportPhysics);
            continue;
        }

        // We want to find the target rotation based on our velocity. This is stored so that we can RInterp
        // smoothly towards this target rotation.
        FRotator TargetRot = Velocity.ToOrientationRotator();

        // We want to clamp our pitch to our max pitch and the negative so that we don't get awkward completely upwards-facing fish.
        TargetRot.Pitch = FMath::Clamp(TargetRot.Pitch, -Species->MaxPitchAngle, Species->MaxPitchAngle);
        TargetRot.Roll = 0.0f;

        // Now we want to smooth our rotation based on the target orientation. This should make our fish rotate smoothly, and ignore any micro-adjustments made through averaging
        // calculations in our simulation.
        FRotator SmoothedRot = FMath::RInterpTo(CurrentBoid->RuntimeData.CurrentRotation, TargetRot, DeltaTime, Species->RotationSmoothness);

        // Rotate our boid smoothly without the pitch and normalize this so that it correctly wraps as a rotation and does not exceed -180 and 180
        FRotator DeltaRot = SmoothedRot - CurrentBoid->RuntimeData.CurrentRotation;
        DeltaRot.Normalize();
        
        // We can add a tilt to our fish based on our Banking Intensity when they're performing a turn.
        float TargetRoll = ClampedRollSize(-DeltaRot.Yaw * Species->BankingIntensity, 35.0f);
        SmoothedRot.Roll = TargetRoll;

        // We then save this smoothed rotation as the current rotation
        CurrentBoid->RuntimeData.CurrentRotation = SmoothedRot;

        // And set these changes in-engine so that we can now visually see the simulation results.
        FishActor->SetActorLocationAndRotation(CurrentBoid->RuntimeData.Location, SmoothedRot, false, nullptr, ETeleportType::TeleportPhysics);
    }
}

// Run our simulation, this is usually done in a substep (based on FixedDeltaTime) so that the simulation runs cleanly at lower and higher FPS. (It is capped to run at 60FPS, while the game may run quicker).
void AInteractableBoidManager::SimulateBoids(float FixedDeltaTime, const TArray<UBoidComponentData*>& ActiveBoids)
{
    // For every boid that we've stored as an active boid array (This will exclude boids that are registered as inactive (SetState) or unregistered (Removed entirely.))
    for (auto* CurrentBoid : ActiveBoids) {
        if (!CurrentBoid || !CurrentBoid->SpeciesData) continue;

        // We store our current information, so that we can modify this safely and perform other calculations on it.
        FVector CurrentLoc = CurrentBoid->RuntimeData.Location;
        FVector CurrentVel = CurrentBoid->RuntimeData.Velocity;
        // We'll store the species data to receive all of the information (Max Speed, Avoidance, Cohesion, Separation weights. Etc Etc.)
        UBoidSpeciesData* Species = CurrentBoid->SpeciesData;

        // We'll store the boid's speed based on the current speed and the individual scale of the boid.
        float ConfiguredSpeed = CurrentBoid->RuntimeData.CurrentSpeed * CurrentBoid->IndividualSpeedScale;
        float ConfiguredMaxSpeed = CurrentBoid->RuntimeData.MaxSpeed * CurrentBoid->IndividualSpeedScale;

        // If our velocity nearly does not exist, by a margin of 1, we'll get the forward vector of the fish instead.
        if (CurrentVel.IsNearlyZero(1.f))  {
            CurrentVel = FVector::ForwardVector * ConfiguredSpeed;
        }

        // Now we'll pre-record these sums for our neighbour calculations.
        FVector AlignmentSum = FVector::ZeroVector;
        FVector CohesionSum = FVector::ZeroVector;
        FVector SeparationSum = FVector::ZeroVector;
        int32 NeighborCount = 0;
        int32 AvoidCount = 0;

        // We'll update the coordinates of our wander target. So long as the timer to refresh these coordinates has wound down.
        CurrentBoid->RuntimeData.PersonalTargetTimer -= FixedDeltaTime;
        if (CurrentBoid->RuntimeData.PersonalTargetTimer <= 0.f || CurrentBoid->RuntimeData.PersonalWanderTarget.IsZero()) {
            // Should the timer be over, we can get a random point within our bounds.
            FVector RawTarget = GetRandomPointInBounds();
            if (BoxExtents.Z <= 20.0f) {
                // Should the simulation radius be too small on the Z axis, we'll enforce it to be on 0 on the simulation center.
                RawTarget.Z = SimulationCenter.Z;
            }
            else {
                // Otherwise, we'll dampen the Z coordinate so it looks smoother and more natural.
                RawTarget.Z = FMath::Lerp(RawTarget.Z, SimulationCenter.Z, 0.6f);
            }
            // And reset the target and target timer.
            CurrentBoid->RuntimeData.PersonalWanderTarget = RawTarget;
            CurrentBoid->RuntimeData.PersonalTargetTimer = FMath::FRandRange(4.f, 8.f);
        }

        // Now we'll check for all of our neighbours. Excluding ourselves, because that will mess up the simulation.
        for (const auto* Neighbor : ActiveBoids) {
            if (Neighbor == CurrentBoid) continue;

            // We perform squared distance calculations because that's much more efficient than performing a square-root calculation on the CPU.
            float DistSq = FVector::DistSquared(CurrentLoc, Neighbor->RuntimeData.Location);
            if (DistSq < FMath::Square(Species->NeighborhoodRadius)) {
                // Should this be within our neighbour radius, we will combine alignment and cohesion based on the neighbour's velocity and location. This will be added together entirely to average out.
                AlignmentSum += Neighbor->RuntimeData.Velocity;
                CohesionSum += Neighbor->RuntimeData.Location;
                // And we store how many neighbours there are to average this out correctly based on all nearby fish.
                NeighborCount++;

                // Should they be uncomfortably close, we'll now add to our avoidance sum.
                if (DistSq < FMath::Square(Species->AvoidanceRadius)) {
                    float Distance = FMath::Sqrt(DistSq);
                    // We check for whether the ddistance is within a margin of avoidance radius.
                    if (Distance < (Species->AvoidanceRadius * 0.75f)) {
                        // And credate a local push direction based on our location subtracted from theirs.
                        FVector PushDir = CurrentLoc - Neighbor->RuntimeData.Location;
                        if (Distance > 1.0f) {
                            // Then we add this to our separation sum, if their distance is greater than 1.
                            SeparationSum += (PushDir.GetSafeNormal() / Distance);
                        }
                        else {
                            // Otherwise, we get a random point 2D and try to separate in that direction.
                            FVector2D Rand2D = FMath::RandPointInCircle(1.0f);
                            SeparationSum += FVector(Rand2D.X, Rand2D.Y, 0.0f);
                        }
                        // And increase our avoidance count to average out that avoidance force.
                        AvoidCount++;
                    }
                }
            }
        }

        // Now we'll add all of our behaviour systems.
        FVector CombinedDesiredDirection = FVector::ZeroVector;

        if (NeighborCount > 0) {
            // Given our neighbours, we'll try to fit in and average out our velocity to match theirs. We'll also align with them based on our alignment weight. 0 will mean we wont align at all.
            // And can skip our alignment calculations.
            FVector AvgVelocity = AlignmentSum / NeighborCount;
            CombinedDesiredDirection += AvgVelocity.GetSafeNormal() * Species->AlignmentWeight;

            // We also now check for the center of mass, this is how we calculate cohesion to make them end up in more spherical, group-like shapes, closer together.
            // This, of course, is then multiplied by our cohesion weight.
            FVector CenterOfMass = CohesionSum / NeighborCount;
            FVector TowardCenterDir = (CenterOfMass - CurrentLoc).GetSafeNormal();
            CombinedDesiredDirection += TowardCenterDir * Species->CohesionWeight;
        }

        // Should there be fish within our radius that we do not like, we will try to avoid them. This is based on our separation weight. Spacing ourselves out.
        if (AvoidCount > 0) {
            CombinedDesiredDirection += (SeparationSum / AvoidCount).GetSafeNormal() * Species->SeparationWeight;
        }

        // Then we'll handle wandering, based on our wander personal wander target and our species wander weight. This is modified by school behaviour.
        FVector TowardWanderDir = (CurrentBoid->RuntimeData.PersonalWanderTarget - CurrentLoc).GetSafeNormal();
        CombinedDesiredDirection += TowardWanderDir * Species->WanderWeight;

        // If there's a custom target specifically (set through blueprints) we will instead wander towards them, repeating this same calculation.
        if (CurrentBoid->RuntimeData.bHasCustomTarget) {
            FVector TowardCustomDir = (CurrentBoid->RuntimeData.IndividualTarget - CurrentLoc).GetSafeNormal();
            CombinedDesiredDirection += TowardCustomDir * Species->TargetWeight;
        }

        // Later, we'll perform a hard-lock on our simulation's bounds detection, so that you cannot exceed it regardless of your velocity. But, we want to perform something softer to make the simulation look good.
        // So we'll create a 25% barrier from the edge of the bounding box and check our distance from that, and if we're within it, we'll find a safe place within the bounding box and return home to that direction.
        FVector DistFromCenter = CurrentLoc - SimulationCenter;
        FVector WarningPerimeter = BoxExtents * 0.75f;

        if (FMath::Abs(DistFromCenter.X) > WarningPerimeter.X ||
            FMath::Abs(DistFromCenter.Y) > WarningPerimeter.Y ||
            FMath::Abs(DistFromCenter.Z) > WarningPerimeter.Z) {
            FVector ReturnHomeDir = (SimulationCenter - CurrentLoc).GetSafeNormal();
            CombinedDesiredDirection += ReturnHomeDir * (Species->TargetWeight * 4.0f);
        }

        // Accelerate should we be able to. This also handles accelerating in our desired direction based on our current velocity, and should compensate for the velocity differences that that would inflict.
        FVector DesiredVelocity = CombinedDesiredDirection.GetSafeNormal() * ConfiguredSpeed;
        FVector RawTargetAcceleration = DesiredVelocity - CurrentVel;
        // We smooth the acceleration so that we do not jerk around, and interpolate it based on our delta time.
        FVector SmoothAcceleration = FMath::VInterpTo(CurrentVel.GetSafeNormal(), RawTargetAcceleration, FixedDeltaTime, 3.0f);

        // Then we can apply our velocity like so.
        CurrentVel += SmoothAcceleration * ConfiguredSpeed * FixedDeltaTime;
        float SpeedRetentionScale = FMath::Lerp(CurrentVel.Size(), ConfiguredSpeed, 4.0f * FixedDeltaTime);
        CurrentVel = CurrentVel.GetSafeNormal() * SpeedRetentionScale;

        // Override any velocities based on an obstacle that is coming our way. This can be cylindrical, spherical, or cubic and it should look good.
        FVector FlattenedWallVelocity = CalculateObstacleAvoidance(CurrentLoc, CurrentVel, Species->ObstacleAvoidanceDistance, CurrentBoid->OwnerActor);
        if (!FlattenedWallVelocity.IsZero()) {
            CurrentVel = FlattenedWallVelocity;
        }


        CurrentVel = CurrentVel.GetClampedToMaxSize(ConfiguredMaxSpeed);

        // Force our extents on the Z axis to remain safely at 0 if our box extents are small, so that the simulation looks good in most states.
        if (BoxExtents.Z <= 20.0f) {
            CurrentVel.Z = 0.0f;
            CurrentLoc.Z = SimulationCenter.Z;
        }
        // Otherwise, we can force a max climb speed so that fish cannot ascend or descend at speeds that would result in them swimming upwards and downwards constantly.
        // This is an issue I ran into. I do not know why. I was never constantly applying a vertical push or pull. That is just what the simulation wanted to do.
        // I am not happy.
        else {
            float MaxClimbSpeed = ConfiguredMaxSpeed * 0.25f;
            CurrentVel.Z = FMath::Clamp(CurrentVel.Z, -MaxClimbSpeed, MaxClimbSpeed);
        }

        CurrentLoc += CurrentVel * FixedDeltaTime;

        // Clamp our location to our "bounding box" so that we cannot actually leave the area. Set this to be slightly larger than the screen-size so that the fish don't just stop dead 
        // in their tracks at the edge of the map as that would look weird.
        CurrentLoc.X = FMath::Clamp(CurrentLoc.X, SimulationCenter.X - BoxExtents.X, SimulationCenter.X + BoxExtents.X);
        CurrentLoc.Y = FMath::Clamp(CurrentLoc.Y, SimulationCenter.Y - BoxExtents.Y, SimulationCenter.Y + BoxExtents.Y);
        CurrentLoc.Z = FMath::Clamp(CurrentLoc.Z, SimulationCenter.Z - BoxExtents.Z, SimulationCenter.Z + BoxExtents.Z);

        // Now return the substepped simulated velocity and loation of the boid so that we can apply it on game-tick.
        // Without substepping (bDoSubstepping), the simulation would find itself a mess.
        CurrentBoid->RuntimeData.Velocity = CurrentVel;
        CurrentBoid->RuntimeData.Location = CurrentLoc;
    }
}

// Return a "clamped" rotation based on the MaxRoll supplied in the SpeciesData data asset.
float AInteractableBoidManager::ClampedRollSize(float Value, float MaxRoll) {
    return FMath::Clamp(Value, -MaxRoll, MaxRoll);
}

FVector AInteractableBoidManager::CalculateObstacleAvoidance(const FVector& Location, const FVector& Velocity, float Distance, AActor* CurrentFishActor) {
    // Well, we cant check anything if the fish is either too slow or the fish doesn't even exist.
    if (!CurrentFishActor || Velocity.IsNearlyZero(10.f)) return FVector::ZeroVector;

    // Store our directions and where the trace should end, projecting it in a straight line in the direction of the fish.
    FVector ForwardDir = Velocity.GetSafeNormal();
    FVector TraceEnd = Location + (ForwardDir * Distance);
    
    // Create some quick collision checks on our simulation tick.
    FHitResult HitResult;
    FCollisionQueryParams TraceParams(FName(TEXT("BoidObstacleTrace")), true);
    TraceParams.bTraceComplex = true;
    
    // Ignore both the boid manager and the fish actor of itself. Not including the self in the ignore list would end up in a constant attempt at avoidance from an obstacle that isn't there.
    TraceParams.AddIgnoredActor(this);
    TraceParams.AddIgnoredActor(CurrentFishActor);

    // Dynamic ignore for other fish so they don't flatten against each other.
    for (const auto* BoidData : ManagedFish) {
        if (BoidData && BoidData->OwnerActor) TraceParams.AddIgnoredActor(BoidData->OwnerActor);
    }

    // Perform a sphere sweep to get any obstacles up ahead, check for only WorldStatic obstacles, so they do not avoid anything else.
    bool bHit = GetWorld()->SweepSingleByChannel(
        HitResult,
        Location,
        TraceEnd, 
        FQuat::Identity,
        ECC_WorldStatic,
        FCollisionShape::MakeSphere(40.f),
        TraceParams
    );

    if (bHit && HitResult.bBlockingHit) {
        float DistanceFactor = FMath::Clamp(1.0f - (HitResult.Distance / Distance), 0.0f, 1.0f);
        // Perform a vector plane project so that we turn our current velocity into a Parallel velocity based on the dot-product of the surface.
        FVector ParallelVelocity = FVector::VectorPlaneProject(Velocity, HitResult.ImpactNormal).GetSafeNormal() * Velocity.Size();
        // We want to blend (through a linear interpolation) the two velocities (Parallel and Target velocity) based on how close the boid is to the obstacle in its way.
        FVector BlendedVelocity = FMath::Lerp(Velocity, ParallelVelocity, DistanceFactor * 1.5f);
        BlendedVelocity += HitResult.ImpactNormal * (Velocity.Size() * 0.2f * DistanceFactor);

        return BlendedVelocity;
    }

    return FVector::ZeroVector;
}

// Check for how many boids are currently being simulated by the BoidManager. This can be changed by altering the MaximumBoids int32 on the BoidManager instance that you have created.
// This cannot be exceeded, and should be used to test whether a new spawn can be handled by the BoidManager or whether it should be stored in an object pool, waiting to be spawned.
// A boid being unregistered *will* free this up. Only unregister once a fish is caught or killed.
// Otherwise, use SetState(EBoidState);
bool AInteractableBoidManager::AreMaxBoidsMet() {
    return ManagedFish.Num() >= MaximumBoids;
}