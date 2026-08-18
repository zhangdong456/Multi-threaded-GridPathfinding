using System.Collections;
using NUnit.Framework;
using Unity.AI.Navigation;
using UnityEngine;
using UnityEngine.AI;
using UnityEngine.TestTools;
using AiNavMesh = UnityEngine.AI.NavMesh;

namespace GridPathfinding.NavMesh.Tests
{
    /// <summary>
    /// End-to-end smoke test for the NavMesh subsystem: bakes a flat 100m x
    /// 100m ground with carved box obstacles at runtime via
    /// NavMeshSurface.BuildNavMesh() (works under -batchmode -nographics),
    /// registers 1000 agents, commands everyone to a random destination, then
    /// simulates 600 frames and checks that the crowd actually moved and paths
    /// were solved.
    ///
    /// Time.captureFramerate pins deltaTime to 1/60 so the simulation advances
    /// by a fixed step per frame even under -batchmode -nographics, where wall
    /// time between frames is near zero.
    /// </summary>
    public class NavMeshSimulationSmokeTest
    {
        const int AgentCount = 1000;
        const int SimFrames = 600;

        [UnityTest]
        public IEnumerator ThousandAgents_Simulate600Frames()
        {
            Time.captureFramerate = 60;
            var rng = new System.Random(12345);

            // ---- ground + carved obstacles under a NavMeshSurface root ----
            var root = new GameObject("NavMeshRoot");
            var surface = root.AddComponent<NavMeshSurface>();
            surface.agentTypeID = 0;
            surface.collectObjects = CollectObjects.Children;
            surface.useGeometry = NavMeshCollectGeometry.RenderMeshes;

            // Default plane is 10x10m, scaled to 100x100m (spans -50..50).
            var ground = GameObject.CreatePrimitive(PrimitiveType.Plane);
            ground.name = "Ground";
            ground.transform.SetParent(root.transform, false);
            ground.transform.localScale = new Vector3(10f, 1f, 10f);

            for (int i = 0; i < 10; i++)
            {
                var b = GameObject.CreatePrimitive(PrimitiveType.Cube);
                b.name = "Obstacle_" + i;
                b.transform.SetParent(root.transform, false);
                float x = -40f + (i % 5) * 20f;
                float z = i < 5 ? -20f : 20f;
                b.transform.position = new Vector3(x, 2f, z);
                b.transform.localScale = new Vector3(6f, 4f, 6f);
                var mod = b.AddComponent<NavMeshModifier>();
                mod.overrideArea = true;
                mod.area = 1; // built-in "Not Walkable" area
            }

            surface.BuildNavMesh();
            Assert.IsNotNull(surface.navMeshData, "runtime NavMesh bake should produce data");

            // ---- NavMeshPathManager ----
            var gmGo = new GameObject("NavMeshPathManager");
            var gm = gmGo.AddComponent<NavMeshPathManager>();

            // ---- agents ----
            var agents = new NavMeshPathAgent[AgentCount];
            var startPositions = new Vector3[AgentCount];
            var goals = new Vector3[AgentCount];
            for (int i = 0; i < AgentCount; i++)
            {
                Vector3 start = RandomNavMeshPosition(rng);
                var go = new GameObject("NPC_" + i);
                go.transform.position = start;
                var agent = go.AddComponent<NavMeshPathAgent>();
                agent.syncTransform = false;
                agents[i] = agent;
                startPositions[i] = start;

                Vector3 goal = RandomNavMeshPosition(rng);
                goals[i] = goal;
                agent.SetDestination(goal);
            }

            // ---- simulate ----
            float t0 = Time.realtimeSinceStartup;
            int frames = 0;
            while (frames < SimFrames)
            {
                frames++;
                yield return null;
            }
            float elapsed = Time.realtimeSinceStartup - t0;
            Time.captureFramerate = 0;

            // ---- stats & assertions ----
            int movedCount = 0;      // displaced more than 1m from spawn
            int successCount = 0;    // arrived near goal, or still moving, or moved a lot
            int registeredCount = 0;
            for (int i = 0; i < AgentCount; i++)
            {
                NavMeshPathAgent agent = agents[i];
                if (agent == null || agent.AgentIndex < 0)
                    continue;
                registeredCount++;

                Vector3 pos = agent.Position;
                float moved = Vector2.Distance(
                    new Vector2(pos.x, pos.z),
                    new Vector2(startPositions[i].x, startPositions[i].z));
                float distToGoal = Vector2.Distance(
                    new Vector2(pos.x, pos.z),
                    new Vector2(goals[i].x, goals[i].z));

                if (moved > 1f)
                    movedCount++;
                if (distToGoal < 1.5f || agent.IsMoving || moved > 2f)
                    successCount++;
            }

            float avgFrameMs = elapsed / SimFrames * 1000f;
            Debug.Log($"[NavMeshSmokeTest] frames={SimFrames} wallElapsed={elapsed:F2}s " +
                      $"avgFrame={avgFrameMs:F2}ms registered={registeredCount} " +
                      $"moved={movedCount} success={successCount} queueLeft={gm.PendingPathRequests}");

            Assert.AreEqual(AgentCount, registeredCount, "all agents should stay registered");
            Assert.GreaterOrEqual(movedCount, (int)(AgentCount * 0.9f),
                "at least 90% of agents should have visibly moved within 600 frames");
            Assert.GreaterOrEqual(successCount, (int)(AgentCount * 0.9f),
                "at least 90% of agents should have arrived or still be moving");
        }

        static Vector3 RandomNavMeshPosition(System.Random rng)
        {
            for (int attempt = 0; attempt < 64; attempt++)
            {
                float x = (float)(rng.NextDouble() * 92.0 - 46.0);
                float z = (float)(rng.NextDouble() * 92.0 - 46.0);
                if (AiNavMesh.SamplePosition(new Vector3(x, 2f, z), out NavMeshHit hit, 5f, AiNavMesh.AllAreas))
                    return hit.position;
            }
            return new Vector3(0f, 2f, 0f); // field center; the snap pass fixes Y
        }
    }
}
