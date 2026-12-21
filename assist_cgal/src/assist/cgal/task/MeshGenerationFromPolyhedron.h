#include <map>
#include <initializer_list>
#include <utility>
#include <vector>
#include <algorithm>
#include <cstddef>
/******************************************************************************
*                 SOFA, Simulation Open-Framework Architecture                *
*                    (c) 2006 INRIA, USTL, UJF, CNRS, MGH                     *
*                                                                             *
* This program is free software; you can redistribute it and/or modify it     *
* under the terms of the GNU Lesser General Public License as published by    *
* the Free Software Foundation; either version 2.1 of the License, or (at     *
* your option) any later version.                                             *
*                                                                             *
* This program is distributed in the hope that it will be useful, but WITHOUT *
* ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or       *
* FITNESS FOR A PARTICULAR PURPOSE. See the GNU Lesser General Public License *
* for more details.                                                           *
*                                                                             *
* You should have received a copy of the GNU Lesser General Public License    *
* along with this program. If not, see <http://www.gnu.org/licenses/>.        *
*******************************************************************************
* Authors: The SOFA Team and external contributors (see Authors.txt)          *
*                                                                             *
* Contact information: contact@sofa-framework.org                             *
******************************************************************************/
#pragma once

// Do not define CGAL_MESH_3_VERBOSE: CGAL enables progress logs via #ifdef.

#include <assist/core/model/Base.h>
#include <assist/core/model/nodes/SimpleTaskNode.h>
#include <assist/core/type/FileName.h>
#include <assist/core/type/Quat.h>

#include <CGAL/version.h>

#include <CGAL/Polyhedron_3.h>
#include <CGAL/Polyhedron_incremental_builder_3.h>
#include <assist/core/type/vector.h>
#include <assist/core/model/tasks/TaskInputs.h>


#if CGAL_VERSION_NR <= CGAL_VERSION_NUMBER(4,9,1)
#include <CGAL/AABB_intersections.h>
#endif
#include <CGAL/Exact_predicates_inexact_constructions_kernel.h>
#include <CGAL/Mesh_3/Robust_intersection_traits_3.h>

#include <CGAL/Mesh_triangulation_3.h>
#include <CGAL/Mesh_complex_3_in_triangulation_3.h>
#include <CGAL/Mesh_criteria_3.h>

#include <CGAL/Polyhedral_mesh_domain_3.h>
#include <CGAL/make_mesh_3.h>
#include <CGAL/refine_mesh_3.h>
#if CGAL_VERSION_NR >= CGAL_VERSION_NUMBER(3,8,0)
#include <CGAL/Polyhedral_mesh_domain_with_features_3.h>
#endif

// IO
#include <CGAL/IO/Polyhedron_iostream.h>


//CGAL
//struct K: public CGAL::Exact_predicates_inexact_constructions_kernel {};
typedef CGAL::Exact_predicates_inexact_constructions_kernel K;

#if CGAL_VERSION_NR >= CGAL_VERSION_NUMBER(3,5,0)
using namespace CGAL::parameters;
#endif


template<class T1, class T2>
bool compare_pair_first(const std::pair<T1,T2>& e1, const std::pair<T1,T2>& e2)
{
    return e1.first < e2.first;
}


namespace assist::cgal
{

class MeshGenerationFromPolyhedron : public core::SimpleTaskNode
                                   , public core::TaskRequirement_Connected
                                   , public core::TaskInput_OnModification
                                   , public core::TaskInput_OnTaskValidation
{
public:

    typedef Vec3d Point;
    typedef Vec3d Coord;
    typedef typename std::vector<Coord> VecCoord;

    typedef Vec3u Triangle;
    typedef Vec4u Quad;
    typedef Vec4u Tetra;

    typedef typename std::vector<Triangle> SeqTriangles;
    typedef typename std::vector<Quad> SeqQuads;
    typedef typename std::vector<Tetra> SeqTetrahedra;

    //Inputs
    core::DataLinkIn<VecCoord> f_X0; ///< Rest position coordinates of the degrees of freedom
    core::DataLinkIn<SeqTriangles> f_triangles; ///< List of triangles
    core::DataLinkIn<SeqQuads> f_quads; ///< List of quads (if no triangles)

    //Outputs
    core::DataOut<VecCoord> f_newX0; ///< New Rest position coordinates from the tetrahedral generation
    core::DataOut<SeqTetrahedra> f_tetrahedra; ///< List of tetrahedra

    //Parameters
    core::Params<bool> frozen; ///< true to prohibit recomputations of the mesh
    core::Params<double> facetAngle; ///< Lower bound for the angle in degrees of the surface mesh facets
    core::Params<double> facetSize; ///< Uniform upper bound for the radius of the surface Delaunay balls
    core::Params<double> facetApproximation; ///< Upper bound for the center-center distances of the surface mesh facets
    core::Params<double> cellRatio; ///< Upper bound for the radius-edge ratio of the tetrahedra
    core::Params<double> cellSize; ///< Uniform upper bound for the circumradii of the tetrahedra in the mesh
#if CGAL_VERSION_NR >= CGAL_VERSION_NUMBER(3,8,0)
    core::Params<double> sharpEdgeAngle; ///< Threshold angle to detect sharp edges in input surface (activated with CGAL 3.8+ if sharpEdgeSize > 0)
    core::Params<double> sharpEdgeSize; ///< Meshing size for sharp feature edges (activated with CGAL 3.8+ if sharpEdgeSize > 0)
#endif
    core::Params<bool> odt; ///< activate odt optimization
    core::Params<bool> lloyd; ///< activate lloyd optimization
    core::Params<bool> perturb; ///< activate perturb optimization
    core::Params<bool> exude; ///< activate exude optimization
    core::Params<int> odt_max_it; ///< odt max iteration number
    core::Params<int> lloyd_max_it; ///< lloyd max iteration number
    core::Params<double> perturb_max_time; ///< perturb maxtime
    core::Params<double> exude_max_time; ///< exude max time
    core::Params<int> ordering; ///< output points and elements ordering (0 = none, 1 = longest bbox axis)
    core::Params<bool> constantMeshProcess; ///< deterministic choice of first point used in meshing process (true = constant output / false = variable output)
    core::Params<unsigned int> meshingSeed; ///< seed used when picking first point in meshing process

//    // Display
//    sofa::core::objectmodel::Data<bool> drawTetras; ///< display generated tetra mesh
//    sofa::core::objectmodel::Data<bool> drawSurface; ///< display input surface mesh
//
    // A modifier creating a triangle with the incremental builder.
    template <class HDS>
    class AddTriangles : public CGAL::Modifier_base<HDS>
    {
    public:
        const VecCoord& points;
        const SeqTriangles& triangles;
        const SeqQuads& quads;

        AddTriangles(const VecCoord& points, const SeqTriangles& triangles, const SeqQuads& quads)
            : points(points), triangles(triangles), quads(quads) {}

        void operator()( HDS& hds)
        {
            typedef typename HDS::Vertex   Vertex;
            typedef typename Vertex::Point CPoint;
            // Postcondition: `hds' is a valid polyhedral surface.
            CGAL::Polyhedron_incremental_builder_3<HDS> polyhedronBuilder( hds, true);

            if (!triangles.empty() || !quads.empty())
            {
                //we assume that the point iterator gives point in ascendant order (0,.. n+1...)
                //std::map<int, Vertex_handle> s2cVertices;

                //polyhedronBuilder.begin_surface(points.size(), triangles.size()+quads.size());
                polyhedronBuilder.begin_surface(points.size(), triangles.size()+2*quads.size());

                for (typename VecCoord::const_iterator itVertex = points.begin() ; itVertex != points.end() ; ++itVertex)
                {
                    Point p = (*itVertex);
                    polyhedronBuilder.add_vertex( CPoint(p[0], p[1], p[2]));
                }

                for (SeqTriangles::const_iterator itTriangle = triangles.begin() ; itTriangle != triangles.end() ; ++itTriangle)
                {
                    Triangle t = (*itTriangle);

                    polyhedronBuilder.begin_facet();
                    polyhedronBuilder.add_vertex_to_facet( t[0]);
                    polyhedronBuilder.add_vertex_to_facet( t[1]);
                    polyhedronBuilder.add_vertex_to_facet( t[2]);
                    polyhedronBuilder.end_facet();

                }
                for (SeqQuads::const_iterator itQuad = quads.begin() ; itQuad != quads.end() ; ++itQuad)
                {
                    Quad t = (*itQuad);

                    polyhedronBuilder.begin_facet();
                    polyhedronBuilder.add_vertex_to_facet( t[0]);
                    polyhedronBuilder.add_vertex_to_facet( t[1]);
                    polyhedronBuilder.add_vertex_to_facet( t[2]);
                    // polyhedronBuilder.add_vertex_to_facet( t[3]);
                    polyhedronBuilder.end_facet();

                    polyhedronBuilder.begin_facet();
                    polyhedronBuilder.add_vertex_to_facet( t[0]);
                    polyhedronBuilder.add_vertex_to_facet( t[2]);
                    polyhedronBuilder.add_vertex_to_facet( t[3]);
                    polyhedronBuilder.end_facet();

                }
                if ( polyhedronBuilder.check_unconnected_vertices() )
                {
                    std::cout << "Remove unconnected vertices" << std::endl;
                    polyhedronBuilder.remove_unconnected_vertices();
                }

                polyhedronBuilder.end_surface();
            }
        }
    };

    MeshGenerationFromPolyhedron()
        : core::TaskRequirement_Connected()
        , core::TaskInput_OnModification()
        , f_X0( _init ("inputPoints", "Rest position coordinates of the degrees of freedom"))
        , f_triangles(_init("inputTriangles", "List of triangles"))
        , f_quads(_init("inputQuads", "List of quads (if no triangles) "))
        , f_newX0( _init ("outputPoints", "New Rest position coordinates from the tetrahedral generation"))
        , f_tetrahedra(_init("outputTetras", "List of tetrahedra"))
        , frozen(_init(false, "frozen", "true to prohibit recomputations of the mesh"))
        , facetAngle(_init(25.0, "facetAngle", "Lower bound for the angle in degrees of the surface mesh facets"))
        , facetSize(_init(0.15, "facetSize", "Uniform upper bound for the radius of the surface Delaunay balls"))
        , facetApproximation(_init(0.008, "facetApproximation", "Upper bound for the center-center distances of the surface mesh facets"))
        , cellRatio(_init(4.0, "cellRatio", "Upper bound for the radius-edge ratio of the tetrahedra"))
        , cellSize(_init(0.2, "cellSize", "Uniform upper bound for the circumradii of the tetrahedra in the mesh"))
#if CGAL_VERSION_NR >= CGAL_VERSION_NUMBER(3,8,0)
        , sharpEdgeAngle(_init(120.0, "sharpEdgeAngle", "Threshold angle to detect sharp edges in input surface (activated with CGAL 3.8+ if sharpEdgeSize > 0)"))
        , sharpEdgeSize(_init(0.0, "sharpEdgeSize", "Meshing size for sharp feature edges (activated with CGAL 3.8+ if sharpEdgeSize > 0)"))
#endif
        , odt(_init(false, "odt", "activate odt optimization"))
        , lloyd(_init(false, "lloyd", "activate lloyd optimization"))
        , perturb(_init(false, "perturb", "activate perturb optimization"))
        , exude(_init(false, "exude", "activate exude optimization"))
        , odt_max_it(_init(200, "odt_max_it", "odt max iteration number"))
        , lloyd_max_it(_init(200, "lloyd_max_it", "lloyd max iteration number"))
        , perturb_max_time(_init(20.0, "perturb_max_time", "perturb maxtime"))
        , exude_max_time(_init(20.0, "exude_max_time", "exude max time"))
        , ordering(_init(0, "ordering", "output points and elements ordering (0 = none, 1 = longest bbox axis)"))
        , constantMeshProcess(_init(false, "constantMeshProcess", "deterministic choice of first point used in meshing process (true = constant output / false = variable output)"))
        , meshingSeed(_init((unsigned int)0, "meshingSeed", "seed used when picking first point in meshing process"))
    //    , drawTetras(_init(false, "drawTetras", "display generated tetra mesh"))
    //    , drawSurface(_init(false, "drawSurface", "display input surface mesh"))
    {
        // Task policies must not inspect links or parameters before the
        // corresponding data members have finished construction.
        addRequirementsConnected({&f_X0});
        // Watch actual inputs only, not output fields owned by this task.
        addInputModification({&f_X0, &f_triangles, &f_quads,
                              &cellSize, &facetAngle, &facetSize,
                              &facetApproximation, &cellRatio,
#if CGAL_VERSION_NR >= CGAL_VERSION_NUMBER(3,8,0)
                              &sharpEdgeAngle, &sharpEdgeSize,
#endif
                              &odt, &lloyd, &perturb, &exude,
                              &odt_max_it, &lloyd_max_it,
                              &perturb_max_time, &exude_max_time});
    }

    // Connecting the graph must not run CGAL. The first mesh is generated
    // when the scene is initialized; later input edits keep their old behavior.
    void init() override {
        m_initialized = true;
        if (isTaskValid()) execute();
    }

    ~MeshGenerationFromPolyhedron() override {
        // Policies are base-class subobjects: their destructors run *after*
        // these member inputs/parameters are gone. Unregister their callbacks
        // while all owned fields are still alive to avoid dangling pointers.
        delInput(&f_X0);
        delInput(&f_triangles);
        delInput(&f_quads);
        auto unregisterParam = [this](core::BaseParams& p) {
            if (auto* link = p.toConnectable()) delInput(link);
        };
        unregisterParam(cellSize);
        unregisterParam(facetAngle);
        unregisterParam(facetSize);
        unregisterParam(facetApproximation);
        unregisterParam(cellRatio);
#if CGAL_VERSION_NR >= CGAL_VERSION_NUMBER(3,8,0)
        unregisterParam(sharpEdgeAngle);
        unregisterParam(sharpEdgeSize);
#endif
        unregisterParam(odt);
        unregisterParam(lloyd);
        unregisterParam(perturb);
        unregisterParam(exude);
        unregisterParam(odt_max_it);
        unregisterParam(lloyd_max_it);
        unregisterParam(perturb_max_time);
        unregisterParam(exude_max_time);
    }

    void on_modification(core::TaskEvent_Modification *) override {
        if (m_initialized) execute();
    }

    void on_validation(core::TaskEvent_TaskValidation *) override {
        if (m_initialized) execute();
    }


    template <class C3t3>
    int countWellCentered(C3t3& c3t3)
    {
        int nb_in = 0;
        const typename C3t3::Triangulation& tri = c3t3.triangulation();
        for (typename C3t3::Cell_iterator cit = c3t3.cells_begin(); cit != c3t3.cells_end(); ++cit )
        {
            if (K().has_on_bounded_side_3_object()(tri.tetrahedron(cit),tri.dual(cit)))
            {
                ++nb_in;
            }
        }
        return nb_in;
    }

    template <class C3t3,class Obj>
    void printStats(C3t3& c3t3, Obj* /*obj*/, const char* step = "")
    {
        int nb_in = countWellCentered(c3t3);
        std::cout << step << ":  number of tetra     = " << c3t3.number_of_cells() << std::endl
                      << " - well-centered tetra = " << ((double)nb_in/(double)c3t3.number_of_cells())*100 << "%"<< std::endl;
    }

    void execute()
    {
        // Domain
        // (we use exact intersection computation with Robust_intersection_traits_3)

    #if CGAL_VERSION_NR >= CGAL_VERSION_NUMBER(3,8,0)
        typedef typename CGAL::Mesh_3::Robust_intersection_traits_3<K> Geom_traits;
        //typedef K Geom_traits;
        typedef typename CGAL::Mesh_polyhedron_3<Geom_traits>::type Polyhedron;
        typedef typename Polyhedron::HalfedgeDS HalfedgeDS;
        typedef typename CGAL::Polyhedral_mesh_domain_with_features_3<Geom_traits, Polyhedron> Mesh_domain;
    #else
        typedef typename CGAL::Mesh_3::Robust_intersection_traits_3<K> Geom_traits;
        typedef typename CGAL::Polyhedron_3<Geom_traits> Polyhedron;
        typedef typename Polyhedron::HalfedgeDS HalfedgeDS;
        typedef typename CGAL::Polyhedral_mesh_domain_3<Polyhedron, Geom_traits> Mesh_domain;
    #endif


        // Triangulation
        typedef typename CGAL::Mesh_triangulation_3<Mesh_domain>::type Tr;
        // Compatible with both old CGAL (Curve_segment_index) and
        // recent CGAL (Curve_index). For this domain, both feature-index
        // types are int, which are also CGAL's C3t3 defaults.
        typedef typename CGAL::Mesh_complex_3_in_triangulation_3<Tr> C3t3;

        // Mesh Criteria
        typedef typename CGAL::Mesh_criteria_3<Tr> Mesh_criteria;
        // typedef typename Mesh_criteria::Facet_criteria Facet_criteria;
        // typedef typename Mesh_criteria::Cell_criteria Cell_criteria;

        // typedef typename C3t3::Facet_iterator Facet_iterator;
        typedef typename C3t3::Cell_iterator Cell_iterator;

        typedef typename Tr::Finite_vertices_iterator Finite_vertices_iterator;
        typedef typename Tr::Vertex_handle Vertex_handle;
        typedef typename Tr::Point Point_3;

        const VecCoord& oldPoints = f_X0.getValue();

        const SeqTriangles* triangles = NULL;
        const SeqQuads* quads = NULL;

        //Avoid memory leak
        SeqTriangles tempTriangles;
        SeqQuads tempQuads;

        if(f_triangles.isConnected())
            triangles = &(f_triangles.getValue());
        else
            triangles = &tempTriangles;
        if(f_quads.isConnected())
            quads = &(f_quads.getValue());
        else
            quads = &tempQuads;


        auto & newPoints = f_newX0.beginEdit();
        auto & tetrahedra = f_tetrahedra.beginEdit();
        newPoints.clear();
        tetrahedra.clear();
        // End output edits on every early return, including invalid inputs.
        auto finishEmpty = [&]() {
            f_newX0.endEdit();
            f_tetrahedra.endEdit();
        };
        if (triangles->empty() && quads->empty())
        {
            finishEmpty();
            return;
        }

        // CGAL::Polyhedral_mesh_domain_3 assumes a valid closed surface.
        // A polyhedron can contain vertices and facets yet still have
        // non-manifold edges; CGAL's AABB tree may then dereference invalid
        // halfedges while constructing the domain. Validate the face soup
        // *before* passing it to CGAL, retaining the original mesh unchanged.
        std::map<std::pair<std::size_t, std::size_t>, std::size_t> edgeIncidence;
        std::size_t invalidFaces = 0;
        auto addFace = [&](std::initializer_list<std::size_t> indices) {
            std::vector<std::size_t> face(indices);
            bool valid = face.size() >= 3;
            for (auto index : face)
                valid = valid && index < oldPoints.size();
            for (std::size_t i = 0; i < face.size(); ++i)
                for (std::size_t j = i + 1; j < face.size(); ++j)
                    valid = valid && face[i] != face[j];
            if (!valid) { ++invalidFaces; return; }
            for (std::size_t i = 0; i < face.size(); ++i) {
                auto a = face[i];
                auto b = face[(i + 1) % face.size()];
                if (a > b) std::swap(a, b);
                ++edgeIncidence[{a, b}];
            }
        };
        for (const auto& triangle : *triangles)
            addFace({static_cast<std::size_t>(triangle[0]),
                     static_cast<std::size_t>(triangle[1]),
                     static_cast<std::size_t>(triangle[2])});
        for (const auto& quad : *quads)
            addFace({static_cast<std::size_t>(quad[0]),
                     static_cast<std::size_t>(quad[1]),
                     static_cast<std::size_t>(quad[2]),
                     static_cast<std::size_t>(quad[3])});
        std::size_t boundaryEdges = 0;
        std::size_t nonManifoldEdges = 0;
        for (const auto& edge : edgeIncidence) {
            if (edge.second == 1) ++boundaryEdges;
            else if (edge.second != 2) ++nonManifoldEdges;
        }
        if (invalidFaces || boundaryEdges || nonManifoldEdges) {
            std::cerr << "MeshGenerationFromPolyhedron: invalid surface mesh ("
                      << invalidFaces << " invalid faces, "
                      << boundaryEdges << " boundary edges, "
                      << nonManifoldEdges << " non-manifold edges); "
                      << "cannot safely construct a CGAL volume domain."
                      << std::endl;
            finishEmpty();
            return;
        }

        /// Create polyhedron
        std::cout << "Create polyhedron"<<std::endl;
        Polyhedron polyhedron;
        AddTriangles<HalfedgeDS> builder(oldPoints, *triangles, *quads);
        polyhedron.delegate(builder);

        std::cout << polyhedron.size_of_vertices() << " vertices, " << polyhedron.size_of_facets() << " facets."<<std::endl;

        if (polyhedron.size_of_vertices() == 0 || polyhedron.size_of_facets() == 0)
        {
            return;
        }
        /// Create domain
        std::cout << "Create domain"<<std::endl;
        Mesh_domain domain(polyhedron);

    #if CGAL_VERSION_NR >= CGAL_VERSION_NUMBER(3,8,0)
        if (sharpEdgeSize.getValue() > 0)
        {
            std::cout << "Detect sharp edges (angle="<<sharpEdgeAngle.getValue()<<")" <<std::endl;
            domain.detect_features(sharpEdgeAngle.getValue());
        }
    #endif

        //    Mesh generation random or deterministic
        if (constantMeshProcess.getValue())
        {
            CGAL::get_default_random() = CGAL::Random(meshingSeed.getValue());
        }
        else
        {
            CGAL::get_default_random() = CGAL::Random();
        }

    #if CGAL_VERSION_NR >= CGAL_VERSION_NUMBER(3,6,0)
        /// Mesh generation
        std::cout << "Create Mesh"<<std::endl;
        Mesh_criteria criteria(
                #if CGAL_VERSION_NR >= CGAL_VERSION_NUMBER(3,8,0)
                    edge_size=sharpEdgeSize.getValue(),
                #endif

                    facet_angle=facetAngle.getValue(), facet_size=facetSize.getValue(), facet_distance=facetApproximation.getValue(),
                    cell_radius_edge_ratio=cellRatio.getValue(), cell_size=cellSize.getValue());
        C3t3 c3t3 = CGAL::make_mesh_3<C3t3>(domain, criteria, no_perturb(), no_exude());

    #else
        // Set mesh criteria
        Facet_criteria facet_criteria(facetAngle.getValue(), facetSize.getValue(), facetApproximation.getValue()); // angle, size, approximation
        Cell_criteria cell_criteria(cellRatio.getValue(), cellSize.getValue()); // radius-edge ratio, size
        Mesh_criteria criteria(facet_criteria, cell_criteria);

        std::cout << "Create Mesh"<<std::endl;
        C3t3 c3t3 = CGAL::make_mesh_3<C3t3>(domain, criteria, no_perturb(), no_exude());
    #endif
        printStats(c3t3,this,"Initial mesh");
    #if CGAL_VERSION_NR >= CGAL_VERSION_NUMBER(3,5,0)
        std::cout << "Optimize Mesh"<<std::endl;
        if(lloyd.getValue())
        {
            CGAL::lloyd_optimize_mesh_3(c3t3, domain, max_iteration_number=lloyd_max_it.getValue());
            printStats(c3t3,this,"Lloyd");
        }
        if(odt.getValue())
        {
            CGAL::odt_optimize_mesh_3(c3t3, domain, max_iteration_number=odt_max_it.getValue());
            printStats(c3t3,this,"ODT");
        }
    #if CGAL_VERSION_NR >= CGAL_VERSION_NUMBER(3,6,0)
        if(perturb.getValue())
        {
            CGAL::perturb_mesh_3(c3t3, domain, time_limit=perturb_max_time.getValue());
            printStats(c3t3,this,"Perturb");
        }
        if(exude.getValue())
        {
            CGAL::exude_mesh_3(c3t3, time_limit=exude_max_time.getValue());
            printStats(c3t3,this,"Exude");
        }
    #else
        if(perturb.getValue())
        {
            CGAL::perturb_mesh_3(c3t3, domain, max_time=perturb_max_time.getValue());
            printStats(c3t3,this,"Perturb");
        }
        if(exude.getValue())
        {
            CGAL::exude_mesh_3(c3t3, max_time=exude_max_time.getValue());
            printStats(c3t3,this,"Exude");
        }
    #endif
    #endif

        const Tr& tr = c3t3.triangulation();

        std::map<Vertex_handle, int> Vnbe;

        for( Cell_iterator cit = c3t3.cells_begin() ; cit != c3t3.cells_end() ; ++cit )
        {
            for (int i=0; i<4; i++)
                ++Vnbe[cit->vertex(i)];
        }

        std::map<Vertex_handle, int> V;
        newPoints.clear();
        int inum = 0;
        int notconnected = 0;
        Point bbmin, bbmax;
        for( Finite_vertices_iterator vit = tr.finite_vertices_begin(); vit != tr.finite_vertices_end(); ++vit)
        {
            Point_3 pointCgal = vit->point();
            Point p;
            p[0] = CGAL::to_double(pointCgal.x());
            p[1] = CGAL::to_double(pointCgal.y());
            p[2] = CGAL::to_double(pointCgal.z());
            if (Vnbe.find(vit) == Vnbe.end() || Vnbe[vit] <= 0)
            {
                ++notconnected;
            }
            else
            {
                V[vit] = inum++;
                if (newPoints.empty())
                    bbmin = bbmax = p;
                else
                    for (size_t c=0; c<p.size(); c++)
                        if (p[c] < bbmin[c]) bbmin[c] = p[c]; else if (p[c] > bbmax[c]) bbmax[c] = p[c];
                newPoints.push_back(p);
            }
        }
        if (notconnected > 0)
            std::cout << "CGAL vertices excluded without incident tetrahedra: "
                      << notconnected << std::endl;

        tetrahedra.clear();
        for( Cell_iterator cit = c3t3.cells_begin() ; cit != c3t3.cells_end() ; ++cit )
        {
            Tetra tetra;
            for (int i=0; i<4; i++)
                tetra[i] = V[cit->vertex(i)];
            tetrahedra.push_back(tetra);
        }

        size_t nbp = newPoints.size();
        size_t nbe = tetrahedra.size();

        switch(ordering.getValue())
        {
        case 0: break;
        case 1:
        {
            int axis = 0;
            for (int c=1; c<3; c++)
                if (bbmax[c]-bbmin[c] > bbmax[axis]-bbmin[axis]) axis=c;
            std::cout << "Ordering along the " << (char)('X'+axis) << " axis."<<std::endl;
            std::vector< std::pair<float,int> > sortArray;
            for (size_t i=0; i<nbp; ++i)
                sortArray.push_back(std::make_pair((float)newPoints[i][axis], i));
            std::sort(sortArray.begin(), sortArray.end(), compare_pair_first<float,int>);
            std::vector<int> old2newP;
            old2newP.resize(nbp);
            VecCoord oldPoints = newPoints;
            for (size_t i=0; i<nbp; ++i)
            {
                newPoints[i] = oldPoints[sortArray[i].second];
                old2newP[sortArray[i].second] = i;
            }
            for (size_t e=0; e<nbe; ++e)
            {
                for (int i=0; i<4; i++)
                    tetrahedra[e][i] = old2newP[tetrahedra[e][i]];
            }
            std::vector< std::pair<int,int> > sortArray2;
            for (size_t e=0; e<nbe; ++e)
            {
                unsigned p = tetrahedra[e][0];
                for (int i=0; i<4; i++)
                    if (tetrahedra[e][i] < p) p = tetrahedra[e][i];
                sortArray2.push_back(std::make_pair(p,e));
            }
            std::sort(sortArray2.begin(), sortArray2.end(), compare_pair_first<int,int>);
            SeqTetrahedra oldTetrahedra = tetrahedra;
            for (size_t i=0; i<nbe; ++i)
            {
                tetrahedra[i] = oldTetrahedra[sortArray2[i].second];
            }
            break;
        }
        default: break;
        }

        std::cout << "Generated mesh: " << nbp << " points, " << nbe << " tetrahedra->"<<std::endl;

    //    frozen.setValue(false);
        meshingSeed.setValue(CGAL::get_default_random().get_seed());

        f_newX0.endEdit();
        f_tetrahedra.endEdit();
    }

    //template <class DataTypes>
    //void MeshGenerationFromPolyhedron<DataTypes>::draw(const sofa::core::visual::VisualParams* vparams)
    //{
    //    if (drawTetras.getValue())
    //    {
    //        helper::ReadAccessor< Data<VecCoord> > x = f_newX0;
    //        helper::ReadAccessor< Data<SeqTetrahedra> > tetrahedra = f_tetrahedra;
    //
    //        vparams->drawTool()->setLightingEnabled(false);
    //        std::vector< type::Vector3 > points[4];
    //        for(size_t i=0; i<tetrahedra->size(); ++i)
    //        {
    //            int a = tetrahedra[i][0];
    //            int b = tetrahedra[i][1];
    //            int c = tetrahedra[i][2];
    //            int d = tetrahedra[i][3];
    //            Coord center = (x[a]+x[b]+x[c]+x[d])*0.125;
    //            Coord pa = (x[a]+center)*(Real)0.666667;
    //            Coord pb = (x[b]+center)*(Real)0.666667;
    //            Coord pc = (x[c]+center)*(Real)0.666667;
    //            Coord pd = (x[d]+center)*(Real)0.666667;
    //
    //            points[0].push_back(pa);
    //            points[0].push_back(pb);
    //            points[0].push_back(pc);
    //
    //            points[1].push_back(pb);
    //            points[1].push_back(pc);
    //            points[1].push_back(pd);
    //
    //            points[2].push_back(pc);
    //            points[2].push_back(pd);
    //            points[2].push_back(pa);
    //
    //            points[3].push_back(pd);
    //            points[3].push_back(pa);
    //            points[3].push_back(pb);
    //        }
    //
    //        vparams->drawTool()->drawTriangles(points[0], sofa::type::RGBAColor(0.0,0.0,1.0,1.0));
    //        vparams->drawTool()->drawTriangles(points[1], sofa::type::RGBAColor(0.0,0.5,1.0,1.0));
    //        vparams->drawTool()->drawTriangles(points[2], sofa::type::RGBAColor(0.0,1.0,1.0,1.0));
    //        vparams->drawTool()->drawTriangles(points[3], sofa::type::RGBAColor(0.5,1.0,1.0,1.0));
    //
    //    }
    //    if (drawSurface.getValue())
    //    {
    //        helper::ReadAccessor< Data<VecCoord> > x = f_X0;
    //        helper::ReadAccessor< Data<SeqTriangles> > triangles = f_triangles;
    //        helper::ReadAccessor< Data<SeqQuads> > quads = f_quads;
    //
    //        if (vparams->displayFlags().getShowWireFrame())
    //            vparams->drawTool()->setPolygonMode(0,true);
    //
    //        vparams->drawTool()->setLightingEnabled(false);
    //        std::vector< type::Vector3 > points;
    //        for(size_t i=0; i<triangles.size(); ++i)
    //        {
    //            int a = triangles[i][0];
    //            int b = triangles[i][1];
    //            int c = triangles[i][2];
    //            Coord pa = x[a];
    //            Coord pb = x[b];
    //            Coord pc = x[c];
    //            points.push_back(pa);
    //            points.push_back(pb);
    //            points.push_back(pc);
    //        }
    //        for(size_t i=0; i<quads.size(); ++i)
    //        {
    //            int a = quads[i][0];
    //            int b = quads[i][1];
    //            int c = quads[i][2];
    //            int d = quads[i][3];
    //            Coord pa = x[a];
    //            Coord pb = x[b];
    //            Coord pc = x[c];
    //            Coord pd = x[d];
    //            points.push_back(pa);
    //            points.push_back(pb);
    //            points.push_back(pc);
    //            points.push_back(pa);
    //            points.push_back(pc);
    //            points.push_back(pd);
    //        }
    //
    //        vparams->drawTool()->drawTriangles(points, sofa::type::RGBAColor(1.0,0.5,0.0,1.0));
    //
    //        if (vparams->displayFlags().getShowWireFrame())
    //            vparams->drawTool()->setPolygonMode(0,false);
    //    }
    //}
private:
    bool m_initialized = false;
};


} //cgal
