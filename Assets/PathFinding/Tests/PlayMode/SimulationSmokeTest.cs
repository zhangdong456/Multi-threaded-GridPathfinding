using System.Collections;
using NUnit.Framework;
using UnityEngine;
using UnityEngine.TestTools;

namespace GridPathfinding.Tests
{
    /// <summary>
    /// End-to-end smoke test: builds a 200x200 grid with 8% random obstacles,
    /// a flat ground collider and 1000 agents, commands everyone to a random
    /// destination, then simulates 600 frames and checks that the crowd
    /// actually moved and paths were solved.
    ///
    /// Time.captureFramerate pins deltaTime to 1/60 so the simulation advances
    /// by a fixed step per frame even under -batchmode -nographics, where wall
    /// time between frames is near zero.
    /// </summary>
    public class SimulationSmokeTest
    {
        const int GridW = 200;
        const int GridH = 200;
        const int AgentCount = 1000;
        const int SimFrames = 600;

        [UnityTest]
        public IEnumerator ThousandAgents_Simulate600Frames()
        {
            Time.captureFramerate = 60;

            // ---- in-memory grid with 8% random blocked cells ----
            var config = ScriptableObject.CreateInstance<GridConfig>();
            config.width = GridW;
            config.height = GridH;
            config.cellSize = 0.5f;
            config.origin = Vector3.zero;
            config.Resize(GridW, GridH);
            var rng = new System.Random(12345);
            for (int i = 0; i < config.blocked.Length; i++)
            {
                if (rng.NextDouble() < 0.08)
                    config.blocked[i] = true;
            }

            // ---- GridManager (configured before Awake via inactive GameObject) ----
            var gmGo = new GameObject("GridManager");
            gmGo.SetActive(false);
            var gm = gmGo.AddComponent<GridManager>();
            gm.config = config;
            gm.groundMask = 1; // built-in Default layer
            gmGo.SetActive(true);

            // ---- flat ground: default plane is 10x10m, scaled to 100x100m ----
            var ground = GameObject.CreatePrimitive(PrimitiveType.Plane);
            ground.name = "Ground";
            ground.layer = 0;
            ground.transform.position = new Vector3(50f, 0f, 50f);
            ground.transform.localScale = new Vector3(10f, 1f, 10f);

            // ---- agents ----
            var agents = new NpcAgent[AgentCount];
            var startPositions = new Vector3[AgentCount];
            var goals = new Vector3[AgentCount];
            for (int i = 0; i < AgentCount; i++)
            {
                Vector3 start = RandomWalkable(config, rng);
                var go = new GameObject("NPC_" + i);
                go.transform.position = start;
                var agent = go.AddComponent<NpcAgent>();
                agent.syncTransform = false;
                agents[i] = agent;
                startPositions[i] = start;

                Vector3 goal = RandomWalkable(config, rng);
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
                NpcAgent agent = agents[i];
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
            Debug.Log($"[SmokeTest] frames={SimFrames} wallElapsed={elapsed:F2}s " +
                      $"avgFrame={avgFrameMs:F2}ms registered={registeredCount} " +
                      $"moved={movedCount} success={successCount} queueLeft={gm.PendingPathRequests}");

            Assert.AreEqual(AgentCount, registeredCount, "all agents should stay registered");
            Assert.GreaterOrEqual(movedCount, (int)(AgentCount * 0.9f),
                "at least 90% of agents should have visibly moved within 600 frames");
            Assert.GreaterOrEqual(successCount, (int)(AgentCount * 0.9f),
                "at least 90% of agents should have arrived or still be moving");
        }

        static Vector3 RandomWalkable(GridConfig config, System.Random rng)
        {
            for (int attempt = 0; attempt < 64; attempt++)
            {
                int x = rng.Next(0, config.width);
                int z = rng.Next(0, config.height);
                if (!config.IsBlocked(x, z))
                {
                    Vector3 p = config.CellToWorld(x, z);
                    p.y = 0.5f;
                    return p;
                }
            }
            return config.CellToWorld(0, 0) + Vector3.up * 0.5f;
        }
    }
}
