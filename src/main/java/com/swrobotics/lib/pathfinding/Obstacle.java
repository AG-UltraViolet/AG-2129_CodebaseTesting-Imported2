// src/main/java/com/swrobotics/lib/pathfinding/Obstacle.java
package com.swrobotics.lib.pathfinding;

import com.fasterxml.jackson.databind.JsonNode;
import com.fasterxml.jackson.databind.ObjectMapper;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.system.Filesystem;

import java.io.File;
import java.io.IOException;
import java.util.ArrayList;
import java.util.Iterator;
import java.util.List;

/** An obstacle for the pathfinder to avoid. */
public abstract class Obstacle {
  abstract void addToJNIObstacleList(long obsHandle);

  /**
   * Loads a set of obstacles from a JSON file.
   *
   * @param fileName path to the file in the deploy directory
   * @return loaded obstacles
   */
  public static List<Obstacle> loadObstaclesFromJson(String fileName) {
    ObjectMapper mapper = new ObjectMapper();

    File file = new File(Filesystem.getDeployDirectory(), fileName);
    List<Obstacle> obstacles = new ArrayList<>();

    try {
      JsonNode rootNode = mapper.readTree(file);
      if (rootNode == null) {
        throw new IOException("Empty obstacle JSON file");
      }

      // elements() supports both JSON arrays and JSON objects
      for (Iterator<JsonNode> iter = rootNode.elements(); iter.hasNext();) {
        JsonNode node = iter.next();
        JsonNode typeNode = node.get("type");
        if (typeNode == null || !typeNode.isTextual()) {
          throw new IOException("Expected string field 'type', got: " + node);
        }

        String type = typeNode.asText();
        Obstacle obs = switch (type) {
          case "Circle" -> new Circle(
              readTranslation2d(node, "center"),
              readDouble(node, "radius"));
          case "Rectangle" -> new Rectangle(
              readTranslation2d(node, "center"),
              readTranslation2d(node, "size"),
              readDouble(node, "rotation"));
          case "Polygon" -> parsePolygon(node);
          default -> throw new IOException("Unknown obstacle type: " + type);
        };
        obstacles.add(obs);
      }
    } catch (IOException e) {
      throw new RuntimeException("Failed to load obstacle JSON from " + fileName, e);
    }

    return obstacles;
  }

  private static Polygon parsePolygon(JsonNode node) throws IOException {
    JsonNode vertsNode = node.get("vertices");
    if (vertsNode == null || !vertsNode.isArray()) {
      throw new IOException("Expected array field 'vertices', got: " + node);
    }

    Translation2d[] vertices = new Translation2d[vertsNode.size()];
    for (int i = 0; i < vertsNode.size(); i++) {
      vertices[i] = parseTranslation2d(vertsNode.get(i), "vertices[" + i + "]");
    }
    return new Polygon(vertices);
  }

  private static Translation2d readTranslation2d(JsonNode node, String fieldName) throws IOException {
    return parseTranslation2d(node.get(fieldName), fieldName);
  }

  private static Translation2d parseTranslation2d(JsonNode point, String context) throws IOException {
    if (point == null || !point.isObject()) {
      throw new IOException("Expected object with 'x' and 'y' for '" + context + "', got: " + point);
    }
    return new Translation2d(readDouble(point, "x"), readDouble(point, "y"));
  }

  private static double readDouble(JsonNode node, String fieldName) throws IOException {
    JsonNode field = node.get(fieldName);
    if (field == null || !field.isNumber()) {
      throw new IOException("Expected numeric field '" + fieldName + "', got: " + node);
    }
    return field.asDouble();
  }
}