#include "Boids/BoidManager.h"
#include "EngineUtils.h"
#include "Kismet/KismetMathLibrary.h"
#include "Kismet/GameplayStatics.h"
#include "Async/ParallelFor.h"

ABoidManager::ABoidManager()
{
    PrimaryActorTick.bCanEverTick = true;
}

// In order to access our boid manager instnace, we can have this static function perform the checks. So it's still within the scope of the boid manager.
ABoidManager* ABoidManager::GetBoidManagerInstance(const UObject* WorldContextObject)
{
    // If there's no object reference, we cannot check anything within the world, so we'll return.
    if (!WorldContextObject) return nullptr;
    // Otherwise, there is a world.
    if (UWorld* World = WorldContextObject->GetWorld()) {
        // We'll create an iterator to find a single aector of ABoidManager using TActorIterator, stored within the EngineUtils header.
        for (TActorIterator<ABoidManager> It(World); It; ++It) {
            // If we manage to find it, we'll de-reference it and return it as it is.
            return *It;
        }
    }
    // Otherwise, there is no boid manager.
    return nullptr;
}


// SIMULATION


void ABoidManager::BeginPlay()
{
    Super::BeginPlay();

    // We'll define our grid area and store some important data such as the number of grid cells we want and the origin (dead center) of the grid.
    TotalGridCells = GridDimensions.X * GridDimensions.Y * GridDimensions.Z;
    GridCells.SetNum(TotalGridCells);

    FVector HalfGridSize = (GridDimensions * CellSize) / 2.0f;
    GridOrigin = GetActorLocation() - HalfGridSize;

    SpawnStoredSpecies();
}

void ABoidManager::SpawnStoredSpecies() {
    // If there isn't a single boid we want to spawn, return so we don't break anything.
    if (SpeciesSpawnMap.Num() == 0) return;

    // Otherwise, loop over every species then store the species in our map along with a few other elements within a FSpeciesWanderPath struct. 
    for (const auto& Element : SpeciesSpawnMap) {
        RegisterSpecies(Element.Key);
    }

    // Now we'll iterate one final time to spawn all of the fish within the spawn map!
    for (const auto& Element : SpeciesSpawnMap) {
        USimBoidSpeciesData* Species = Element.Key;
        int32 CountToSpawn = Element.Value;

        if (!Species || CountToSpawn <= 0) continue;

        UInstancedStaticMeshComponent* FoundISMC = GetMeshOfSpecies(Species);
        if (!FoundISMC) continue;

        // So long as our previous set-up was successful with the fish, we can now actually spawn each fish that should exist!
        for (int32 i = 0; i < CountToSpawn; ++i) {
            AddBoidToSim(Species, FoundISMC);
        }
    }
}

// Now we'll update where the wander target is of each fish species.
void ABoidManager::UpdatePerSpeciesWanderTargets(float DeltaTime)
{
    for (auto& Element : SpeciesWanderPaths)
    {
        USimBoidSpeciesData* Profile = Element.Key;
        FSpeciesWanderPath& Path = Element.Value;

        if (!Profile) continue;

        float MoveSpeed = (Profile->MinSpeed + Profile->MaxSpeed) * 0.5f;

        // If there's bait / this is an event and we want to make them swim to a corner.
        if (bUseGlobalWanderTarget)
        {
            Path.CurrentWanderTargetPoint = GlobalWanderTarget;
            /* Path.CurrentWanderTargetPoint.Z = GetActorLocation().Z; */

            FVector ToGlobalTarget = Path.CurrentWanderTargetPoint - Path.TargetAnchor;
            /* ToGlobalTarget.Z = 0.0f;  */

            if (ToGlobalTarget.SizeSquared() > 40000.0f) 
            {
                FVector TargetDirection = ToGlobalTarget.GetSafeNormal();
                Path.WanderAngle = FMath::Atan2(TargetDirection.Y, TargetDirection.X);
                
                Path.TargetAnchor += TargetDirection * MoveSpeed * DeltaTime;
                continue; 
            }
        }

        Path.TimeUntilNextTargetSelection -= DeltaTime;

        bool bTimeExpired = (Path.TimeUntilNextTargetSelection <= 0.0f);
        bool bArrivedAtTarget = (FVector::DistSquared(Path.TargetAnchor, Path.CurrentWanderTargetPoint) < 90000.0f);

        FVector AnchorOffset = Path.TargetAnchor - GetActorLocation();
        bool bHitBoundaryWall = (AnchorOffset.SizeSquared() > (BoundsRadius * 0.85f * BoundsRadius * 0.85f));

        // Force new random point generation should any of these rules be broken.
        if (bTimeExpired || bArrivedAtTarget || bHitBoundaryWall) {
            float RandomAngle = FMath::FRandRange(-PI, PI);
            FVector RandomDir = FMath::VRand();

            float RandomRadius = FMath::FRandRange(BoundsRadius * 0.2f, BoundsRadius * 0.8f);
            FVector NewTarget = GetActorLocation() + (RandomDir * RandomRadius);

            float SafetyBuffer = 150.0f; 

            Path.CurrentWanderTargetPoint = NewTarget;
            Path.TimeUntilNextTargetSelection = FMath::FRandRange(40.0f, 80.0f);
        }

        FVector HeadingToTarget = (Path.CurrentWanderTargetPoint - Path.TargetAnchor);
        FVector FlatHeading = HeadingToTarget;
        FlatHeading.Z = 0.0f;
        
        if (!FlatHeading.IsNearlyZero()) {
            Path.WanderAngle = FMath::Atan2(FlatHeading.Y, FlatHeading.X);
        }
        
        Path.TargetAnchor += HeadingToTarget.GetSafeNormal() * MoveSpeed * DeltaTime;
    }
}

// This grid is the most important part of the operation, allowing our spatial mathematics so that we can correctly identify fish within a cell and update it,
// Without this, we wouldn't be able to use as many fish as we have here, as they'd all be checking against each-other equally.
void ABoidManager::UpdateSpatialGrid()
{
    // So we'll reset our total number of grid cells without deallocating from the heap. This should save time when reallocating the memory as we'd just be flipping to a new memory address rather than creating new ones.
    for (int32 i = 0; i < TotalGridCells; ++i) {
        GridCells[i].Reset();
    }

    // Then for each fish, we'll get the cell index based on the fish's current location and then store that in our now reset array of grid cells.
    for (int32 i = 0; i < Boids.Num(); ++i) { 
        Boids[i].CurrentCellIndex = GetCellIndex(Boids[i].Location);
        GridCells[Boids[i].CurrentCellIndex].Add(i);
    }
}

// We need to get the grid-local location of the boid in order to perform a lot of our checks. So we'll make this little function to make life easier!
int32 ABoidManager::GetCellIndex(const FVector& Location) const
{
    // We'll get the local position of the boid.
    FVector LocalPos = Location - GridOrigin;

    // Then calculate this locally on the grid, using cell size and our grid dimensions.
    int32 GridX = FMath::Clamp(FMath::FloorToInt(LocalPos.X / CellSize), 0, (int32)GridDimensions.X - 1);
    int32 GridY = FMath::Clamp(FMath::FloorToInt(LocalPos.Y / CellSize), 0, (int32)GridDimensions.Y - 1);
    int32 GridZ = FMath::Clamp(FMath::FloorToInt(LocalPos.Z / CellSize), 0, (int32)GridDimensions.Z - 1);

    // And then we'll do some other maths in order to get our actual index. (Index 1 on the X axis. 2 on the Y axis. 3 on the Z axis. All multiplied and added together will make the exact cell the boid is on,.)
    return GridX + (GridY * GridDimensions.X) + (GridZ * GridDimensions.X * GridDimensions.Y);
}

// Now we can perform actions every game tick.
void ABoidManager::Tick(float DeltaTime)
{
    Super::Tick(DeltaTime);

    if (!bRunSimulation) { return; }

    float ClampedDelta = FMath::Min(DeltaTime, 0.2f);

    const float MaxSubstepTime = 0.01666f; 
    float TimeRemaining = ClampedDelta;

    while (TimeRemaining > 0.0f) {

        if (AreActionsQueued()) {
            RunQueuedActions();
        }

        float CurrentSubstep = FMath::Min(TimeRemaining, MaxSubstepTime);

        UpdatePerSpeciesWanderTargets(CurrentSubstep);
        UpdateSpatialGrid();

        // We'll reset our frame predators array and find all of our predators again, storing them in our frame predators array once more.
        FramePredators.Reset();
        for (const FBoidObject& Fish : Boids)
        {
            if (Fish.SpeciesProfile && Fish.SpeciesProfile->bIsPredator)
            {
                FBoidObstacle Threat;
                Threat.Location = Fish.Location;
                Threat.Radius = Fish.SpeciesProfile->FrightRadius;
                Threat.AvoidanceForceWeight = Fish.SpeciesProfile->ScareWeight;
                FramePredators.Add(Threat);
            }
        }
    
        // Now we'll run all of our acceleration methods in parallel, based on the number of boids that exist within our boids array.
        ParallelAccelarations.SetNumUninitialized(Boids.Num());
        ParallelFor(Boids.Num(), [this, CurrentSubstep](int32 Index){
            ParallelAccelarations[Index] = CalculateBoidForcesParallel(Index, CurrentSubstep);
        });

        for (int32 i = 0; i < Boids.Num(); ++i) {
            FBoidObject& Boid = Boids[i];
            USimBoidSpeciesData* Profile = Boid.SpeciesProfile;

            Boid.Acceleration = ParallelAccelarations[i];
            Boid.Velocity += Boid.Acceleration * CurrentSubstep;

            Boid.Velocity.Z *= Profile->VerticalFreedomMultiplier;
            Boid.Velocity = Boid.Velocity.GetClampedToSize(Profile->MinSpeed, Profile->MaxSpeed);

            Boid.Location += Boid.Velocity * CurrentSubstep;

            if (Boid.Location.Z > DesiredZ) {
                Boid.Location.Z = DesiredZ;
                if (Boid.Velocity.Z > 0.0f) {
                    Boid.Velocity.Z *= -0.5f;
                }
            }
        }

        TimeRemaining -= CurrentSubstep;
    }

    // Once we've performed all of our calculations, we can actually apply those forces to the fish.
    for (int32 i = 0; i < Boids.Num(); ++i) {
        FBoidObject& Boid = Boids[i];
        USimBoidSpeciesData* Profile = Boid.SpeciesProfile;

        FTransform InstanceTransform;
        InstanceTransform.SetLocation(Boid.Location);
        
        FRotator TargetRotation = Boid.Velocity.ToOrientationRotator();
        TargetRotation.Pitch *= Profile->VerticalFreedomMultiplier; 

        FQuat CurrentQuat = Boid.CurrentVisualRotation.Quaternion();
        FQuat TargetQuat = TargetRotation.Quaternion();
        FQuat SmoothedQuat = FQuat::Slerp(CurrentQuat, TargetQuat, 8.0f * ClampedDelta);
        
        Boid.CurrentVisualRotation = SmoothedQuat.Rotator();

        float YawDelta = FMath::FRandRange(-1.0f, 1.0f); 
        float DeltaRotation = FMath::ClampAngle(TargetRotation.Yaw - Boid.CurrentVisualRotation.Yaw, -180.0f, 180.0f);
        
        float BankingRoll = FMath::Clamp(DeltaRotation * 2.5f, -35.0f, 35.0f);
        float IdleWobble = FMath::Sin(GetWorld()->GetTimeSeconds() * 5.0f + i) * 4.0f;
        
        FRotator FinalRenderRotator = Boid.CurrentVisualRotation;
        FinalRenderRotator.Roll = BankingRoll + IdleWobble;

        InstanceTransform.SetRotation(FinalRenderRotator.Quaternion());

        // We'll also re-set the scale, so that our fish does not scale down to 0 after a single frame.
        InstanceTransform.SetScale3D(Boid.PersonalScale);

        if (UInstancedStaticMeshComponent** FoundISMC = MeshComponentsMap.Find(Profile)) {
            // And we'll then update our static mesh so it moves as it should, and if it's the final instance in an array, we'll mark our mesh as dirty so it is forced to redraw.
            bool bIsLast = (i == (Boids.Num() - 1));
            (*FoundISMC)->UpdateInstanceTransform(Boid.MeshInstanceIndex, InstanceTransform, true, bIsLast, true);
        }
    }
}

// We perform our calculations in parallel but we apply our forces instead in sync during the game thread. Performing these in parallel frees up the main thread to do other, much more important calculations.
// And allows us to mutate multiple more fish with more complex behavioural patterns.
FVector ABoidManager::CalculateBoidForcesParallel(int32 CurrentBoidIndex, float DeltaTime) const
{
    // We'll store the current fish and grab the fish's attached data asset (profile)
    const FBoidObject& CurrentBoid = Boids[CurrentBoidIndex];
    USimBoidSpeciesData* Profile = CurrentBoid.SpeciesProfile;

    // We'll then cache these values to ensure that they are not mutated before we perform our operations.
    FVector ForwardHeading = CurrentBoid.Velocity.GetSafeNormal();
    float VisionThreshold = FMath::Cos(FMath::DegreesToRadians(Profile->PeripheralVisionAngle));

    // And we'll define all of our forces before we mutate them, so they're accessible at the bottom of the scope.
    FVector SeparationForce = FVector::ZeroVector;
    FVector AlignmentForce = FVector::ZeroVector;
    FVector CohesionForce = FVector::ZeroVector;
    FVector PredatorAvoidanceForce = FVector::ZeroVector; 
    FVector EnvironmentAvoidanceForce = FVector::ZeroVector; 

    FVector AverageVelocity = FVector::ZeroVector;
    FVector CenterOfMass = FVector::ZeroVector;
    int32 NeighbourCount = 0;

    // If the fish is not a predator, we want to check for predators around.
    if (!Profile->bIsPredator)
    {
        // So we'll find all of the predators that we have stored inside our FramePredators array (cached on begin-play when fish are instantiated)
        for (const FBoidObstacle& Threat : FramePredators)
        {
            // We'll perform squared maths for checking efficiency.
            float DistSq = FVector::DistSquared(CurrentBoid.Location, Threat.Location);
            float RadSq = Threat.Radius * Threat.Radius;

            if (DistSq < RadSq)
            {
                // If this passes, then we can square root.
                float Distance = FMath::Sqrt(DistSq);
                if (Distance > 0.1f)
                {
                    // Now we'll apply an exponential flee direction away from the predator's current location. This'll apply each frame.
                    FVector FleeDirection = (CurrentBoid.Location - Threat.Location).GetSafeNormal();
                    float NormalDist = FMath::Max(Distance / Threat.Radius, 0.01f);
                    float PanicIntensity = 1.0f / (NormalDist * NormalDist); 
                    PredatorAvoidanceForce += (FleeDirection * PanicIntensity * Threat.AvoidanceForceWeight);
                }
            }
        }
    }
    
    // We'll now get the local cell index of our current fish.
    FVector LocalPos = CurrentBoid.Location - GridOrigin;
    // And store the center point of the fish based on the cell size.
    int32 CenterX = FMath::FloorToInt(LocalPos.X / CellSize);
    int32 CenterY = FMath::FloorToInt(LocalPos.Y / CellSize);
    int32 CenterZ = FMath::FloorToInt(LocalPos.Z / CellSize);

    // We allocate 27 integers to our CPU stack to prevent mass heap allocation during these for loops.
    // We can then just mutate it during the loops, as this is quicker than allocation.
    int32 ProcessedCells[27];
    // This is used to store the number of de-duplicated processable cells that we'll iterate over later.
    int32 UniqueCellCount = 0;

    // Now we perform our spatial loop. We're doing so in three dimensions so we just need to iterate three times on X, Y and Z.
    // We start our index at -1 in order to account for 3 dimensions spatially. 9 on the bottom row, 9 in the middle, 9 on top. 27 total.
    for (int32 x = -1; x <= 1; ++x) {
        for (int32 y = -1; y <= 1; ++y) {
            for (int32 z = -1; z <= 1; ++z) {
                // We'll grab the location of the next target cell index relative to the central cell of the fish we're checking.
                int32 TargetX = FMath::Clamp(CenterX + x, 0, (int32)GridDimensions.X - 1);
                int32 TargetY = FMath::Clamp(CenterY + y, 0, (int32)GridDimensions.Y - 1);
                int32 TargetZ = FMath::Clamp(CenterZ + z, 0, (int32)GridDimensions.Z - 1);

                // We'll then perform the same location-to-cell maths as done many times before.
                int32 TargetCellIndex = TargetX + (TargetY * GridDimensions.X) + (TargetZ * GridDimensions.X * GridDimensions.Y);
                
                // We'll then create a boolean to check for whether this cell already exists.
                bool bAlreadyProcessed = false;
                for (int32 idx = 0; idx < UniqueCellCount; ++idx) {
                    if (ProcessedCells[idx] == TargetCellIndex) {
                        // If it exists already inside processed cells, we'll skip.
                        bAlreadyProcessed = true;
                        break;
                    }
                }
                if (!bAlreadyProcessed) {
                    // If it hasn't been processed, we'll iterate unique cell count and set that index to our target cell index.
                    ProcessedCells[UniqueCellCount++] = TargetCellIndex; 
                }
            }
        }
    }

    // Now we can iterate over our de-duplicated cells.
    for (int32 i = 0; i < UniqueCellCount; ++i) {
        // So we'll gather all boids within the specific cell we're iterating on.
        const TArray<int32>& CellBoids = GridCells[ProcessedCells[i]];
        const int32* BoidPtr = CellBoids.GetData();
        const int32 Count = CellBoids.Num();

        // Now we'll iterate over each boid within the cell.
        for (int32 j = 0; j < Count; ++j) {
            // We'll store the index of this specific boid to run some checks.
            int32 OtherBoidIndex = BoidPtr[j];
            if (OtherBoidIndex == CurrentBoidIndex) continue;
            const FBoidObject& OtherBoid = Boids[OtherBoidIndex];
            
            // Once we have the data from the boid, we can check its species profile. If this profile does not exist, we can skip.
            if (Profile->GetName() != OtherBoid.SpeciesProfile->GetName()) continue;

            // Square maths is quicker than an expensive square-root calculation. So, we'll square the distance and the radius to perform these checks.
            float DistSq = FVector::DistSquared(CurrentBoid.Location, OtherBoid.Location);
            float RadiusSq = Profile->NeighborRadius * Profile->NeighborRadius;

            // If the distance is less than the radius,
            if (DistSq < RadiusSq) {
                // We'll get a safe normal from the local location.
                FVector ToNeighbor = (OtherBoid.Location - CurrentBoid.Location).GetSafeNormal();
                // And create a new look angle for vision calculations.
                float LookAngleDot = FVector::DotProduct(ForwardHeading, ToNeighbor);
                // Should the look angle be less than the Vision Threshold, we can skip.
                if (LookAngleDot < VisionThreshold) continue;

                // Otherwise, now we can do our square root operation, since it's within safe bounds.
                float Distance = FMath::Sqrt(DistSq);
                // So long as the distance is larger than 0.1, we want to push the fish away.
                if (Distance > 0.1f) {
                    FVector PushAwayVector = (CurrentBoid.Location - OtherBoid.Location).GetSafeNormal();
                    // We get the normal of the distance from the fish.
                    float NormalDistance = FMath::Max(Distance / Profile->NeighborRadius, 0.01f);
                    // We then square that exponentially. 
                    float SeparationStrength = 1.0f / (NormalDistance * NormalDistance);
                    SeparationStrength = FMath::Min(SeparationStrength, 15.0f); 
                    // And apply a push-away vector (Our Separation Force.) 
                    SeparationForce += (PushAwayVector * SeparationStrength);
                }
                // We'll then calculate all of our averges for schooling behaviour.
                AverageVelocity += OtherBoid.Velocity;
                CenterOfMass += OtherBoid.Location;
                // Ensuring to store the neighbour count iteratively so we have an accurate number of fish within a school.
                NeighbourCount++;
            }
        }
    }

    // Now we can average out all of the information relative to our neighbours.
    if (NeighbourCount > 0) {
        AverageVelocity /= NeighbourCount;
        AlignmentForce = (AverageVelocity - CurrentBoid.Velocity);

        CenterOfMass /= NeighbourCount;
        CohesionForce = (CenterOfMass - CurrentBoid.Location);
    }

    // We'll get where the center of the area is relative to our fish's location.
    FVector BoundsForce = FVector::ZeroVector;
    FVector OffsetFromManager = CurrentBoid.Location - GetActorLocation();
    
    if (OffsetFromManager.SizeSquared() > (BoundsRadius * BoundsRadius))
    {
        // Deterministic randomization. Good numbers.
        float SeedX = FMath::Sin(static_cast<float>(CurrentBoidIndex) * 12.9898f) * 43758.5453f;
        float SeedY = FMath::Cos(static_cast<float>(CurrentBoidIndex) * 78.233f)  * 43758.5453f;
        float SeedZ = FMath::Sin(static_cast<float>(CurrentBoidIndex) * 45.1642f) * 43758.5453f;
        
        float RandFractX = SeedX - FMath::FloorToFloat(SeedX);
        float RandFractY = SeedY - FMath::FloorToFloat(SeedY);
        float RandFractZ = SeedZ - FMath::FloorToFloat(SeedZ);
        FVector PseudoRandomDir;

        // Find a random point within the target, near the spawn radius, and go there.
        PseudoRandomDir.X = RandFractX * 2.0f - 1.0f;
        PseudoRandomDir.Y = RandFractY * 2.0f - 1.0f;
        // Force the Z to always be negative. By absoluting and signing it.
        PseudoRandomDir.Z = -FMath::Abs(RandFractZ);
        PseudoRandomDir.Z *= Profile->VerticalFreedomMultiplier;
        PseudoRandomDir.Normalize();

        FVector UniqueReturnPoint = GetActorLocation() + (PseudoRandomDir * (BoundsRadius * 0.5f));

        if (UniqueReturnPoint.Z > DesiredZ) {
            UniqueReturnPoint.Z = DesiredZ - 100.0f; 
        }
        FVector DesiredDirection = (UniqueReturnPoint - CurrentBoid.Location).GetSafeNormal();
        BoundsForce = (DesiredDirection * Profile->MaxSpeed - CurrentBoid.Velocity) * DeltaTime * 10.0;
    }

    // Now we'll handle our wandering behaviour.
    FVector WanderSteeringForce = FVector::ZeroVector;
    float PathAngle = 0.0f;
    
    // If we find our wander path data struct, relative to the fish's data asset (profile) we can add wandering behaviour.
    if (const FSpeciesWanderPath* FoundPath = SpeciesWanderPaths.Find(Profile))
    {
        // We'll give the fish an individual target, being its own personal wander offset added onto the target anchor of the species.
        FVector IndividualTarget = FoundPath->TargetAnchor + CurrentBoid.PersonalWanderOffset;
        PathAngle = FoundPath->WanderAngle;

        // Now we'll makes ure that this target is flattened, so it cannot try to climb past the ceiling.
        FVector FlatTarget = FVector(IndividualTarget.X, IndividualTarget.Y, 0.0f);
        FVector FlatBoidPos = FVector(CurrentBoid.Location.X, CurrentBoid.Location.Y, 0.0f);
        
        // We'll try to calculate the velocity needed to get to that location based on our max speed.
        FVector DesiredVelocity = (FlatTarget - FlatBoidPos).GetSafeNormal() * Profile->MaxSpeed;
        WanderSteeringForce = (DesiredVelocity - CurrentBoid.Velocity);
        WanderSteeringForce.Z = 0.0f; 
    }

    FVector CeilingForce = FVector::ZeroVector;

    float DistanceToCeiling = DesiredZ - CurrentBoid.Location.Z;
    if (DistanceToCeiling < CeilingBufferThickness && DistanceToCeiling >= 0.0f) {
        float Penetration = 1.0f - (DistanceToCeiling / CeilingBufferThickness);
        CeilingForce.Z = -(Penetration * Penetration) * Profile->MaxSpeed * 2.0f;
    }
    else if (DistanceToCeiling < 0.0f) {
        CeilingForce.Z = DistanceToCeiling * 10.0f * DeltaTime;
    }

    // Now we'll define our total acceleration before returning it.
    FVector TotalAcceleration = FVector::ZeroVector;
    EnvironmentAvoidanceForce = CalculateObstacleAvoidance(CurrentBoid.Location);
    // We apply all of our forces based on profile weights and previous calculations.
    TotalAcceleration += SeparationForce * Profile->SeparationWeight;
    TotalAcceleration += AlignmentForce * Profile->AlignmentWeight;
    TotalAcceleration += CohesionForce * Profile->CohesionWeight;
    TotalAcceleration += BoundsForce * BoundsWeight;
    TotalAcceleration += WanderSteeringForce * Profile->WanderWeight;
    // We apply avoidance vectors to our acceleration to make sure we spread out away from predators.
    TotalAcceleration += PredatorAvoidanceForce;
    TotalAcceleration += EnvironmentAvoidanceForce;
    TotalAcceleration.Z *= Profile->VerticalFreedomMultiplier;

    // Now we want to apply flattneing on the Z axis.
    float TargetZ = DesiredZ;
    float ZDelta = TargetZ - CurrentBoid.Location.Z;
    float LinearIntensity = 1.0f - Profile->VerticalFreedomMultiplier;
    float SpringIntensity = LinearIntensity * LinearIntensity * LinearIntensity * LinearIntensity;
    FVector DepthCorrectionForce = FVector(0.0f, 0.0f, ZDelta * 2.0f * SpringIntensity) * DeltaTime;

    TotalAcceleration += DepthCorrectionForce;
    TotalAcceleration += CeilingForce;

    // And now we can return our acceleration in parallel (Thread Safe) without actually mutating the fish's data (Thread Unsafe)
    return TotalAcceleration;
}

// Obstacles are a key part of boid simulations. Without registering obstacles we're ensuring that our fish will just swim freely, without interacting with anything in the world.
// We have a custom object (ACBoidObstacleComponent) that can attach to any object and will run this on begin-play. This simulation will then account for this obstacle in its CalculateObstacleAvoidance function.
void ABoidManager::RegisterStaticObstacle(FVector Location, float Radius, float ForceWeight)
{
    FBoidObstacle NewObstacle;
    NewObstacle.Location = Location;
    NewObstacle.Radius = Radius;
    NewObstacle.AvoidanceForceWeight = ForceWeight;
    StaticObstacles.Add(NewObstacle);
}

// Now we can calulate our static obstacle avoidance.
FVector ABoidManager::CalculateObstacleAvoidance(const FVector& BoidLocation) const
{
    FVector AvoidanceSteering = FVector::ZeroVector;
 
    // We'll get a reference to each obstacle as a set of pointers. Using GetData() turns our pointer into an array of sorts.
    const FBoidObstacle* StaticObstaclePtr = StaticObstacles.GetData();
    const int32 StaticCount = StaticObstacles.Num();

    // Now we'll iterate over each static obstacle.
    for (int32 i = 0; i < StaticCount; ++i)
    {
        // We'll get a correct reference to our single obstacle.
        const FBoidObstacle& Obstacle = StaticObstaclePtr[i];
        
        // We'll perform squared maths as this is more efficent than square-root maths for checking obstacles.
        float DistSq = FVector::DistSquared(BoidLocation, Obstacle.Location);
        float RadiusSq = Obstacle.Radius * Obstacle.Radius;

        if (DistSq < RadiusSq)
        {
            // If the squares are checked, we can now perform our more expensive checks with square root.
            float Distance = FMath::Sqrt(DistSq);
            if (Distance > 0.1f)
            {
                // And apply a "flee" direction to our fish. This can be directly controlled on the static object, allowing you to add an avoidance weight to the obstacle to make the fish spread differently.
                // You can also directly alter the radius on the ACBoidObstacleComponent to change how far away this will apply from.
                FVector FleeDirection = (BoidLocation - Obstacle.Location).GetSafeNormal();
                float NormalizedDistance = FMath::Max(Distance / Obstacle.Radius, 0.01f);
                // We perform the same exponential calculations based on the normalized distance from the object and apply an intensity based on that curve.
                float DangerIntensity = 1.0f / (NormalizedDistance * NormalizedDistance); 
                // And then store this as avoidance.
                AvoidanceSteering += FleeDirection * DangerIntensity * Obstacle.AvoidanceForceWeight;
            }
        }
    }

    // The results will compound from the loop and create normalized movement based on how close a fish is to multiple obstacles, predators and the likes. We can now return this.
    return AvoidanceSteering;
}


// MUTATION


void ABoidManager::AddBoidToSim(USimBoidSpeciesData* Species, UInstancedStaticMeshComponent* InstancedStaticMeshComponent) {
    FBoidObject NewBoid;
    NewBoid.SpeciesProfile = Species;

    NewBoid.Location = GetActorLocation() + UKismetMathLibrary::RandomPointInBoundingBox(FVector::ZeroVector, FVector(SpawnRadius));
    NewBoid.Location.Z = DesiredZ;

    FVector FlatVelocityDir = FMath::VRand();
    FlatVelocityDir.Z = 0.0f;
    FlatVelocityDir.Normalize();

    NewBoid.Velocity = FlatVelocityDir * FMath::FRandRange(Species->MinSpeed, Species->MaxSpeed);
    NewBoid.PersonalScale = FVector(FMath::FRandRange(0.75f, 1.25f));
    NewBoid.PersonalSpeedVariance = FMath::FRandRange(0.85f, 1.15f);

    FVector RandomDir = FMath::VRand();
    RandomDir.Z *= 0.0f;
    RandomDir.Normalize();
    NewBoid.PersonalWanderOffset = RandomDir * FMath::FRandRange(20.0f, 60.0f);

    FTransform SpawnTransform;
    SpawnTransform.SetLocation(NewBoid.Location);
    SpawnTransform.SetRotation(NewBoid.Velocity.ToOrientationQuat());
    SpawnTransform.SetScale3D(NewBoid.PersonalScale);

    NewBoid.MeshInstanceIndex = (InstancedStaticMeshComponent)->AddInstance(SpawnTransform);
    
    Boids.Add(NewBoid);
}
    
void ABoidManager::RemoveBoidFromSim(int32 BoidId)
{
    // Make sure that we're validating that the boid actually exists. If it does not, we can return early.
    if (!Boids.IsValidIndex(BoidId)) { return; }

    // Otherwise, there's an object we need to remove and a static mesh.
    const FBoidObject& TargetBoid = Boids[BoidId];
    USimBoidSpeciesData* Profile = TargetBoid.SpeciesProfile;

    // We'll find the mesh instance and store the mesh index that we need to remove (being ours) and the final index of the instanced array.
    if (UInstancedStaticMeshComponent* ISMC = GetMeshOfSpecies(Profile)) {
        if (ISMC) {
            int32 InstanceIndexToRemove = TargetBoid.MeshInstanceIndex;
            int32 LastInstanceIndex = ISMC->GetInstanceCount() - 1;

            // If the fish we're removing isn't immediately the last one.
            if (InstanceIndexToRemove < LastInstanceIndex) {
                // We need to find the specific fish that has that index.
                for (FBoidObject& OtherBoid : Boids) {
                    if (OtherBoid.SpeciesProfile == Profile && OtherBoid.MeshInstanceIndex == LastInstanceIndex) {
                        // And then we can update this pointer for the mesh instance index to instead use this one, and then force-update its ISMC.
                        OtherBoid.MeshInstanceIndex = InstanceIndexToRemove;

                        FTransform MovingTransform;
                        ISMC->GetInstanceTransform(LastInstanceIndex, MovingTransform, true);
                        ISMC->UpdateInstanceTransform(InstanceIndexToRemove, MovingTransform, true, false, true);
                        break;
                    }
                }
            }

            // We can now finally remove the static mesh associated with this fish, as we do not need to interact with it anymore.
            ISMC->RemoveInstance(LastInstanceIndex);
        }
    }

    // Then we remove it from our boids array.
    Boids.RemoveAt(BoidId);
    UE_LOG(LogTemp, Warning, TEXT("Removed boid at index: %i"), BoidId);
    // We can safely decrement the remaining IDs by one since a fish was removed.
    for (int32& RemainingId : QueuedDeletions) {
        if (RemainingId > BoidId) {
            RemainingId--;
        }
    }
}

FVector ABoidManager::GetBoidLocation(int32 BoidId) {
    if (!Boids.IsValidIndex(BoidId)) { return FVector::ZeroVector; }
    FBoidObject& CurrentBoid = Boids[BoidId];
    FVector WorldPos = CurrentBoid.Location;
    return FVector::ZeroVector;
}

int32 ABoidManager::GetClosestBoidIndex(FVector AtLocation, float InRange) {
    int32 ClosestBoidIndex = INDEX_NONE;
    float ClosestDistanceSq = InRange * InRange;

    FVector LocalPos = AtLocation - GridOrigin;
    
    int32 CenterX = FMath::FloorToInt(LocalPos.X / CellSize);
    int32 CenterY = FMath::FloorToInt(LocalPos.Y / CellSize);
    int32 CenterZ = FMath::FloorToInt(LocalPos.Z / CellSize);

    int32 ProcessedCells[27];
    int32 UniqueCellCount = 0;

    for (int32 x = -1; x <= 1; ++x) {
        for (int32 y = -1; y <= 1; ++y) {
            for (int32 z = -1; z <= 1; ++z) {
                int32 TargetX = FMath::Clamp(CenterX + x, 0, (int32)GridDimensions.X - 1);
                int32 TargetY = FMath::Clamp(CenterY + y, 0, (int32)GridDimensions.Y - 1);
                int32 TargetZ = FMath::Clamp(CenterZ + z, 0, (int32)GridDimensions.Z - 1);

                int32 TargetCellIndex = TargetX + (TargetY * GridDimensions.X) + (TargetZ * GridDimensions.X * GridDimensions.Y);
                
                bool bAlreadyProcessed = false;
                for (int32 idx = 0; idx < UniqueCellCount; ++idx) {
                    if (ProcessedCells[idx] == TargetCellIndex) {
                        bAlreadyProcessed = true;
                        break;
                    }
                }
                if (!bAlreadyProcessed) {
                    ProcessedCells[UniqueCellCount++] = TargetCellIndex; 
                }
            }
        }
    }

    for (int32 i = 0; i < UniqueCellCount; ++i) {
        const TArray<int32>& BoidsInCell = GridCells[ProcessedCells[i]];
        if (BoidsInCell.Num() > 0) {
            for (int32 BoidIndex : BoidsInCell) {
                if (Boids.IsValidIndex(BoidIndex)) {
                    const FBoidObject& CheckBoid = Boids[BoidIndex];
                    
                    float DistSq = FVector::DistSquared(AtLocation, CheckBoid.Location);

                    if (DistSq < ClosestDistanceSq) {
                        ClosestDistanceSq = DistSq;
                        ClosestBoidIndex = BoidIndex;
                    }
                }
            }
        }
    }

    return ClosestBoidIndex;
}

void ABoidManager::SetSimulationRun(bool bShouldSimulationRun) {
    bRunSimulation = bShouldSimulationRun;
}

bool ABoidManager::GetIsSimulationRunning() {
    return bRunSimulation;
}

bool ABoidManager::AreActionsQueued() {
    return (QueuedDeletions.Num() + QueuedAdditions.Num()) > 0;
}

void ABoidManager::RunQueuedActions() {
    // Perform a quick sort to put the largest ID first. It makes removal easier.
    QueuedDeletions.Sort([](const int32& A, const int32& B) { return A > B; });

    for (int32 ID : QueuedDeletions) {
        RemoveBoidFromSim(ID);
    }
    
    for (USimBoidSpeciesData* Species : QueuedAdditions) {
        if (!CanSpawnSpecies(Species)) {
            RegisterSpecies(Species);
        }
        AddBoidToSim(Species, GetMeshOfSpecies(Species));
    }

    QueuedDeletions.Empty();
    QueuedAdditions.Empty();
}

void ABoidManager::QueueAddBoidToSim(USimBoidSpeciesData* InData) {
    QueuedAdditions.Add(InData);
}

void ABoidManager::QueueRemoveBoidFromSim(int32 BoidId) {
    QueuedDeletions.Add(BoidId);
}

bool ABoidManager::CanSpawnSpecies(USimBoidSpeciesData* Species) {
    return !(GetMeshOfSpecies(Species) == nullptr);
}

void ABoidManager::RegisterSpecies(USimBoidSpeciesData* Species) {
    if (!Species || !Species->FishMesh) return;

    // We'll create our custom wander target struct so that boids will correctly follow their species target.
    FSpeciesWanderPath NewPath;
    NewPath.WanderAngle = FMath::FRandRange(0.0f, UE_TWO_PI);
    NewPath.TargetAnchor = GetActorLocation();
        
    // We'll then store this inside our SpeciesWanderPaths map, in order to make each species of fish spread out differently.
    SpeciesWanderPaths.Add(Species, NewPath);

    // We'll create an instanced static mesh component and then attach it to our BoidManager. We'll set the static mesh to that of our fish.
    UInstancedStaticMeshComponent* NewISMC = NewObject<UInstancedStaticMeshComponent>(this);
    NewISMC->SetupAttachment(GetRootComponent());
    NewISMC->SetStaticMesh(Species->FishMesh);
    // We'll disable physics collisions as they're likely to cause issues. We have other data-driven methods for detection anyway.
    if (!bEnableBoidCollision) {
        NewISMC->SetCollisionEnabled(ECollisionEnabled::NoCollision);
        NewISMC->SetGenerateOverlapEvents(false);
    }
    NewISMC->RegisterComponent();
    // We'll store this within our mesh components map.
    MeshComponentsMap.Add(Species, NewISMC);
}

UInstancedStaticMeshComponent* ABoidManager::GetMeshOfSpecies(USimBoidSpeciesData* Species) {
    if (UInstancedStaticMeshComponent** FoundMesh = MeshComponentsMap.Find(Species)) {
        return *FoundMesh;
    }
    return nullptr;
}

void ABoidManager::SetGlobalWanderTarget(FVector Location, bool bUseTarget) {
    bUseGlobalWanderTarget = bUseTarget;
    GlobalWanderTarget = Location;
}

void ABoidManager::RemoveGlobalWanderTarget() {
    bUseGlobalWanderTarget = false;
    GlobalWanderTarget = FVector::ZeroVector;
}

FVector ABoidManager::GetGlobalWanderTargetPosition() {
    return GlobalWanderTarget;
}

int32 ABoidManager::GetTotalBoidCount() {
    return Boids.Num();
}