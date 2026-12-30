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

#include <assist/core/model/Base.h>
#include <assist/core/model/nodes/SimpleTaskNode.h>
#include <assist/core/type/FileName.h>
#include <assist/core/type/Quat.h>
#include <assist/image/data/ImageData.h>
#include <assist/image/data/ImageTransform.h>
//#include <ros2/cimg/CImgData.h>


#include <CGAL/version.h>
#include <CGAL/Exact_predicates_inexact_constructions_kernel.h>
#include <CGAL/Mesh_triangulation_3.h>
#include <CGAL/Mesh_complex_3_in_triangulation_3.h>
#include <CGAL/Mesh_criteria_3.h>
#if defined(__has_include)
#  if __has_include(<CGAL/Labeled_mesh_domain_3.h>)
#    include <CGAL/Labeled_mesh_domain_3.h>
#    define ASSIST_CGAL_HAS_LABELED_MESH_DOMAIN 1
#  else
#    include <CGAL/Labeled_image_mesh_domain_3.h>
#    define ASSIST_CGAL_HAS_LABELED_MESH_DOMAIN 0
#  endif
#else
#  include <CGAL/Labeled_image_mesh_domain_3.h>
#  define ASSIST_CGAL_HAS_LABELED_MESH_DOMAIN 0
#endif
#include <CGAL/Mesh_domain_with_polyline_features_3.h>
#include <CGAL/make_mesh_3.h>
#include <CGAL/refine_mesh_3.h>
#include <CGAL/Image_3.h>
#include <CGAL/Weighted_point_3.h>
#include <assist/core/type/vector.h>
#include <assist/core/model/tasks/TaskInputs.h>
#include <cstdlib>


#define SQR(X)   ((X)*(X))

#if CGAL_VERSION_NR >= CGAL_VERSION_NUMBER(3,5,0)
using namespace CGAL::parameters;
#endif

//CGAL
typedef CGAL::Exact_predicates_inexact_constructions_kernel K;

template<class T1, class T2>
bool compare_pair_first(const std::pair<T1,T2>& e1, const std::pair<T1,T2>& e2)
{
    return e1.first < e2.first;
}

namespace assist::cgal
{

using namespace assist::image;


class MeshGenerationFromImage : public core::SimpleTaskNode
                              , public core::TaskRequirement_Connected
                              , public core::TaskInput_OnModification
                              , public core::TaskInput_OnTaskValidation
{

public:

    typedef Vec3d Point;
    typedef Vec4u Tetra;
    typedef std::vector<Vec4u> SeqTetrahedra;
	// Domain
    // (we use exact intersection computation with Robust_intersection_traits_3)

#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wdeprecated-declarations"
    #if ASSIST_CGAL_HAS_LABELED_MESH_DOMAIN
    typedef CGAL::Labeled_mesh_domain_3<K> Image_domain;
#else
    typedef CGAL::Labeled_image_mesh_domain_3<CGAL::Image_3,K> Image_domain;
#endif
    typedef CGAL::Mesh_domain_with_polyline_features_3<Image_domain> Mesh_domain;
#pragma GCC diagnostic pop

    typedef K::Point_3 Point3;

    typedef std::vector<Point3>	 Polyline;
    typedef std::list<Polyline>	 Polylines;

    // Triangulation
    typedef typename CGAL::Mesh_triangulation_3<Mesh_domain>::type Tr;
    // Corner/curve indices are int for Mesh_domain_with_polyline_features_3.
// Let CGAL use its default index types so this compiles with both the old
// Curve_segment_index API and the newer Curve_index API.
    typedef typename CGAL::Mesh_complex_3_in_triangulation_3<Tr> C3t3;

    // Mesh Criteria
    typedef typename CGAL::Mesh_criteria_3<Tr> Mesh_criteria;
    typedef typename Mesh_criteria::Facet_criteria Facet_criteria;
    typedef typename Mesh_criteria::Cell_criteria Cell_criteria;

    typedef typename C3t3::Facet_iterator Facet_iterator;
    typedef typename C3t3::Cell_iterator Cell_iterator;

    typedef typename Tr::Finite_vertices_iterator Finite_vertices_iterator;
    typedef typename Tr::Vertex_handle Vertex_handle;
    typedef typename Tr::Point Point_3;
	typedef CGAL::Mesh_constant_domain_field_3<Mesh_domain::R,
                                           Mesh_domain::Index> Sizing_field;

public:


    //Inputs
    core::DataLinkIn< image::BaseImageData>   d_image; ///< image input
    core::DataLinkIn< image::ImageTransform > d_transform; ///< 12-param vector for trans, rot, scale, ...
    core::DataLinkIn<std::vector<Vec3d>>      d_features; ///< features (1D) that will be preserved in the mesh

    //Outputs
    core::DataOut<std::vector<Vec3d> >   d_newX0; ///< New Rest position coordinates from the tetrahedral generation
    core::DataOut<std::vector<Vec4u> >   d_tetrahedra; ///< List of tetrahedra
    core::DataOut<std::vector<int> >     d_tetraDomain; ///< domain of each tetrahedron
    core::DataOut<std::vector<double> >  d_outputCellData; ///< Output cell data
    core::Params<std::vector<int>> d_label; ///< label to be resized to a specific cellSize
    core::Params<std::vector<double>> d_labelCellSize; ///< Uniform upper bound for the circumradii of the tetrahedra in the mesh by label
    core::Params<std::vector<double>> d_labelCellData; ///< 1D cell data by label

    //Parameters
    core::Params<double> d_edgeSize; ///< Edge size criterium (needed for polyline features
    core::Params<double> d_facetAngle; ///< Lower bound for the angle in degrees of the surface mesh facets
    core::Params<double> d_facetSize; ///< Uniform upper bound for the radius of the surface Delaunay balls
    core::Params<double> d_facetApproximation; ///< Upper bound for the center-center distances of the surface mesh facets
    core::Params<double> d_cellRatio; ///< Upper bound for the radius-edge ratio of the tetrahedra
    core::Params<double> d_cellSize; ///< Uniform upper bound for the circumradii of the tetrahedra in the mesh
    core::Params<bool> d_odt; ///< activate odt optimization
    core::Params<bool> d_lloyd; ///< activate lloyd optimization
    core::Params<bool> d_perturb; ///< activate perturb optimization
    core::Params<bool> d_exude; ///< activate exude optimization
    core::Params<int> d_odtMaxIt; ///< odt max iteration number
    core::Params<int> d_lloydMaxIt; ///< lloyd max iteration number
    core::Params<double> d_perturbMaxTime; ///< perturb maxtime
    core::Params<double> d_exudeMaxTime; ///< exude max time
    core::Params<int> d_ordering; ///< Output points and elements ordering (0 = none, 1 = longest bbox axis)
    core::Params<bool> d_frozen; ///< true to prohibit recomputations of the mesh
    core::Params<bool> d_autoGenerate; ///< if false, defer CGAL until explicitly re-enabled


    // Display
//    Data<bool> d_drawTetras; ///< display generated tetra mesh

    std::vector<int> m_tetraDomainLabels;


    MeshGenerationFromImage()
        : core::TaskRequirement_Connected(&d_image,&d_transform)
        , core::TaskInput_OnModification(&d_image)
        , d_image(_init("image","image input"))
        , d_transform(_init("transform" , "12-param vector for trans, rot, scale, ..."))
        , d_features( _init ("features", "features (1D) that will be preserved in the mesh"))
        , d_newX0( _init ("outputPoints", "New Rest position coordinates from the tetrahedral generation"))
        , d_tetrahedra(_init("outputTetras", "List of tetrahedra"))
        , d_tetraDomain(_init("outputTetrasDomains", "domain of each tetrahedron"))
        , d_outputCellData(_init("outputCellData", "Output cell data"))
        , d_label(_init("label", "label to be resized to a specific cellSize"))
        , d_labelCellSize(_init("labelCellSize", "Uniform upper bound for the circumradii of the tetrahedra in the mesh by label"))
        , d_labelCellData(_init("labelCellData", "1D cell data by label"))
        , d_edgeSize(_init(2.0, "edgeSize", "Edge size criterium (needed for polyline features"))
        , d_facetAngle(_init(25.0, "facetAngle", "Lower bound for the angle in degrees of the surface mesh facets"))
        , d_facetSize(_init(0.15, "facetSize", "Uniform upper bound for the radius of the surface Delaunay balls"))
        , d_facetApproximation(_init(0.008, "facetApproximation", "Upper bound for the center-center distances of the surface mesh facets"))
        , d_cellRatio(_init(4.0, "cellRatio", "Upper bound for the radius-edge ratio of the tetrahedra"))
        , d_cellSize(_init(1.0, "cellSize", "Uniform upper bound for the circumradii of the tetrahedra in the mesh"))
        , d_odt(_init(false, "odt", "activate odt optimization"))
        , d_lloyd(_init(false, "lloyd", "activate lloyd optimization"))
        , d_perturb(_init(false, "perturb", "activate perturb optimization"))
        , d_exude(_init(false, "exude", "activate exude optimization"))
        , d_odtMaxIt(_init(200, "odt_max_it", "odt max iteration number"))
        , d_lloydMaxIt(_init(200, "lloyd_max_it", "lloyd max iteration number"))
        , d_perturbMaxTime(_init(20.0, "perturb_max_time", "perturb maxtime"))
        , d_exudeMaxTime(_init(20.0, "exude_max_time", "exude max time"))
        , d_ordering(_init(0, "ordering", "Output points and elements ordering (0 = none, 1 = longest bbox axis)"))
        , d_frozen(_init(false, "frozen", "true to prohibit recomputations of the mesh"))
        , d_autoGenerate(_init(true, "autoGenerate", "Generate on input change and task validation; set false to defer expensive meshing until enabled"))
    //    , d_drawTetras(_init(false, "drawTetras", "display generated tetra mesh"))
    {
        // Params<bool> virtual-base conversion requires a constructed object.
        addInputModification({&d_autoGenerate});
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

        std::cout << step << ":  number of tetra     = " << c3t3.number_of_cells() << std::endl;
        std::cout << step << ":  well-centered tetra = " << ((double)nb_in/(double)c3t3.number_of_cells())*100 << "%"<< std::endl;
    }

    void on_modification(core::TaskEvent_Modification *) override {
        // The load-only scene bench validates construction and wiring.  A
        // connected medical image must not launch a full CGAL solve when the
        // runner explicitly disabled initialization and simulation.
        if (std::getenv("ASSIST_SCENE_TEST_SKIP_INIT") == nullptr && d_autoGenerate.getValue()) execute();
    }

    void on_validation(core::TaskEvent_TaskValidation *) override {
        if (std::getenv("ASSIST_SCENE_TEST_SKIP_INIT") == nullptr && d_autoGenerate.getValue()) execute();
    }

    void execute()
    {
        // A frozen mesh must not leave output Data objects in edit mode.
        if (d_frozen.getValue()) return;

        auto & newPoints = d_newX0.beginEdit();
        auto & tetrahedra = d_tetrahedra.beginEdit();
        auto & tetraDomain = d_tetraDomain.beginEdit();

        // Features are optional. DataLinkIn::getValue() dereferences its source,
        // so reading a disconnected pin would crash before meshing starts.
        const auto* connectedFeatures = d_features.getValuePtr();
        const std::vector<Vec3d> emptyFeatures;
        const auto& fts = connectedFeatures ? *connectedFeatures : emptyFeatures;


        newPoints  .clear();
        tetrahedra .clear();
        tetraDomain.clear();

        // Create domain
        std::cout << "Create domain"<<std::endl;;
        CGAL::Image_3 image3;


        if(!(d_image.getValue().empty()))
        {
            const auto& source = d_image.getValue();
            const auto pixelType = source.pixelType();
            // CGAL's labeled image domain expects one scalar per voxel.
            // An unsupported format must never silently truncate medical labels.
            if (source.channels() != 1 || !source.isPacked() ||
                (pixelType != image::PixelType::UInt8 &&
                 pixelType != image::PixelType::UInt16 &&
                 pixelType != image::PixelType::Int16)) {
                std::cerr << "MeshGenerationFromImage: expected a packed, single-channel"
                             " 8/16-bit integer volume" << std::endl;
                return;
            }
            const std::size_t dataSize = source.buffersize();
            // ImageIO names are global in older CGAL releases.
            using namespace CGAL;
            _image* vrnimage = _initImage();
            if (!vrnimage) {
                std::cerr << "MeshGenerationFromImage: ImageIO header allocation failed" << std::endl;
                return;
            }
            // Image_3 now owns the ImageIO image and frees it on every exit path.
            image3 = CGAL::Image_3(vrnimage);
            vrnimage->vectMode = VM_SCALAR;
            vrnimage->xdim = source.width();
            vrnimage->ydim = source.height();
            vrnimage->zdim = source.volumeDepth(); // Z slices, never bytes per channel
            vrnimage->vdim = 1;
            vrnimage->vx = d_transform.getValue().getScale()[0];
            vrnimage->vy = d_transform.getValue().getScale()[1];
            vrnimage->vz = d_transform.getValue().getScale()[2];
            vrnimage->tx = float(d_transform.getValue().getPos()[0]);
            vrnimage->ty = float(d_transform.getValue().getPos()[1]);
            vrnimage->tz = float(d_transform.getValue().getPos()[2]);
            vrnimage->rx = float(d_transform.getValue().getOrientation()[0]);
            vrnimage->ry = float(d_transform.getValue().getOrientation()[1]);
            vrnimage->rz = float(d_transform.getValue().getOrientation()[2]);
            vrnimage->endianness = END_LITTLE;
            vrnimage->wdim = source.bytesPerChannel();
            vrnimage->wordKind = WK_FIXED;
            vrnimage->sign = pixelType == image::PixelType::Int16 ? SGN_SIGNED : SGN_UNSIGNED;
            vrnimage->data = ImageIO_alloc(dataSize);
            if (!vrnimage->data) {
                std::cerr << "MeshGenerationFromImage: ImageIO voxel allocation failed" << std::endl;
                return;
            }
            std::memcpy(vrnimage->data, source.data(), dataSize);
        }
        else
        {
            std::cerr << "ERROR : image filename is empty"<<std::endl;
            return;
        }


        #if ASSIST_CGAL_HAS_LABELED_MESH_DOMAIN
        Image_domain image_domain =
            Image_domain::create_labeled_image_mesh_domain(image3);
        Mesh_domain domain(image_domain);
#else
        Mesh_domain domain(image3);
#endif

        int volume_dimension = 3;
        Sizing_field size(d_cellSize.getValue());

        if (d_label.getValue().size() == d_labelCellSize.getValue().size())
        {
            for (unsigned int i=0; i<d_label.getValue().size(); ++i)
            {
                size.set_size(d_labelCellSize.getValue()[i], volume_dimension,
                    domain.index_from_subdomain_index(d_label.getValue()[i]));
            }
        }
        else
        {
            std::cerr << "ERROR : label and labelCellSize must have the same size... otherwise cellSize "
                << d_cellSize.getValue() << " will be apply for all layers"<<std::endl;;
        }


    #if CGAL_VERSION_NR >= CGAL_VERSION_NUMBER(3,6,0)
        std::cout << "Create Mesh"<<std::endl;;
        Mesh_criteria criteria(edge_size=d_edgeSize.getValue(),
            facet_angle=d_facetAngle.getValue(), facet_size=d_facetSize.getValue(), facet_distance=d_facetApproximation.getValue(),
            cell_radius_edge_ratio=d_cellRatio.getValue(), cell_size=size);

        size_t nfts = fts.size();
        Polylines polylines (nfts);

        if (nfts > 0)
            std::cout << "Explicitly defined 0D features: #" << nfts<<std::endl;;

        size_t fi = 0;

        Vector3 translation = Vector3(image3.image()->tx, image3.image()->ty, image3.image()->tz);
        for (Polylines::iterator l = polylines.begin(); l != polylines.end(); l++, fi++) {
            Vec3d ft = fts[fi];

            ft = ft - translation;

            K::Point_3 p=K::Point_3(ft[0],ft[1], ft[2]);
            l->push_back(p);
            K::Point_3 p1=K::Point_3(ft[0], ft[1], ft[2]);
            l->push_back(p1);
        }
        domain.add_features(polylines.begin(), polylines.end());

        C3t3 c3t3 = CGAL::make_mesh_3<C3t3>(domain, criteria, no_perturb(), no_exude());


    #else
        // Set mesh criteria
        Facet_criteria facet_criteria(d_facetAngle.getValue(), d_facetSize.getValue(), d_facetApproximation.getValue()); // angle, size, approximation
        Cell_criteria cell_criteria(d_cellRatio.getValue(), d_cellSize.getValue()); // radius-edge ratio, size
        Mesh_criteria criteria(facet_criteria, cell_criteria);

        msg_info(this) << "Create Mesh";
        C3t3 c3t3 = CGAL::make_mesh_3<C3t3>(domain, criteria, no_perturb(), no_exude());
    #endif // CGAL_VERSION_NR >= CGAL_VERSION_NUMBER(3,6,0)
        printStats(c3t3,this,"Initial mesh");
    #if CGAL_VERSION_NR >= CGAL_VERSION_NUMBER(3,5,0)
        std::cout << "Optimize Mesh"<<std::endl;;
        if(d_lloyd.getValue())
        {
            CGAL::lloyd_optimize_mesh_3(c3t3, domain, max_iteration_number=d_lloydMaxIt.getValue());
            printStats(c3t3,this,"Lloyd");
        }
        if(d_odt.getValue())
        {
            CGAL::odt_optimize_mesh_3(c3t3, domain, max_iteration_number=d_odtMaxIt.getValue());
            printStats(c3t3,this,"ODT");
        }
    #if CGAL_VERSION_NR >= CGAL_VERSION_NUMBER(3,6,0)
        if(d_perturb.getValue())
        {
            CGAL::perturb_mesh_3(c3t3, domain, time_limit=d_perturbMaxTime.getValue());
            printStats(c3t3,this,"Perturb");
        }
        if(d_exude.getValue())
        {
            CGAL::exude_mesh_3(c3t3, time_limit=d_exudeMaxTime.getValue());
            printStats(c3t3,this,"Exude");
        }
    #else
        if(d_perturb.getValue())
        {
            CGAL::perturb_mesh_3(c3t3, domain, max_time=d_perturbMaxTime.getValue());
            printStats(c3t3,this,"Perturb");
        }
        if(d_exude.getValue())
        {
            CGAL::exude_mesh_3(c3t3, max_time=d_exudeMaxTime.getValue());
            printStats(c3t3,this,"Exude");
        }
    #endif // CGAL_VERSION_NR >= CGAL_VERSION_NUMBER(3,6,0)
    #endif // CGAL_VERSION_NR >= CGAL_VERSION_NUMBER(3,5,0)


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
                std::cout << "CGAL vertex excluded without incident tetrahedron: "
                          << p << std::endl;
                ++notconnected;
            }
            else
            {
                V[vit] = inum++;
                if (newPoints.empty())
                    bbmin = bbmax = p;
                else
                    for (unsigned int c=0; c<p.size(); c++)
                        if (p[c] < bbmin[c]) bbmin[c] = p[c]; else if (p[c] > bbmax[c]) bbmax[c] = p[c];

                Vector3 rotation = Vector3(image3.image()->rx, image3.image()->ry, image3.image()->rz);
                Quat q = Quat::createQuaterFromEuler(rotation*M_PI/180.0);
                p= q.rotate(p);

                Vector3 translation = Vector3(image3.image()->tx, image3.image()->ty, image3.image()->tz);
                newPoints.push_back(p+translation);
            }
        }
        if (notconnected > 0)
            std::cout << "CGAL vertices excluded without incident tetrahedra: "
                      << notconnected << std::endl;

        tetrahedra.clear();
        tetraDomain.clear();
        m_tetraDomainLabels.clear();
        for( Cell_iterator cit = c3t3.cells_begin() ; cit != c3t3.cells_end() ; ++cit )
        {
            Tetra tetra;

            for (int i=0; i<4; i++)
                tetra[i] = V[cit->vertex(i)];
            tetrahedra.push_back(tetra);
            if( std::find(m_tetraDomainLabels.begin(),m_tetraDomainLabels.end(),c3t3.subdomain_index(cit)) == m_tetraDomainLabels.end()) {
                m_tetraDomainLabels.push_back(c3t3.subdomain_index(cit));
            }
            tetraDomain.push_back(c3t3.subdomain_index(cit));
        }

        size_t nbp = newPoints.size();
        size_t nbe = tetrahedra.size();

        switch(d_ordering.getValue())
        {
        case 0: break;
        case 1:
        {
            int axis = 0;
            for (int c=1; c<3; c++)
                if (bbmax[c]-bbmin[c] > bbmax[axis]-bbmin[axis]) axis=c;
            std::cout << "Ordering along the " << (char)('X'+axis) << " axis."<<std::endl;;
            std::vector< std::pair<float,int> > sortArray;
            for (size_t i=0; i<nbp; ++i)
                sortArray.push_back(std::make_pair((float)newPoints[i][axis], i));
            std::sort(sortArray.begin(), sortArray.end(), compare_pair_first<float,int>);
            std::vector<int> old2newP;
            old2newP.resize(nbp);
            std::vector<Vec3d> oldPoints = newPoints;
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
                unsigned int p = tetrahedra[e][0];
                for (int i=0; i<4; i++)
                    if (tetrahedra[e][i] < p) p = tetrahedra[e][i];
                sortArray2.push_back(std::make_pair(p,e));
            }
            std::sort(sortArray2.begin(), sortArray2.end(), compare_pair_first<int,int>);
            SeqTetrahedra oldTetrahedra = tetrahedra;
            std::vector<int> oldTetraDomains = tetraDomain;
            for (size_t i=0; i<nbe; ++i)
            {
                tetrahedra[i] = oldTetrahedra[sortArray2[i].second];
                tetraDomain[i] = oldTetraDomains[sortArray2[i].second];
            }
            break;
        }
        default: break;
        }

        auto & data = d_outputCellData.beginEdit();
        data.clear();
        if (d_label.getValue().size() != d_labelCellData.getValue().size())
        {
            // labelCellData is user configuration, not a writable output.
            // Preserve supplied label values, padding only missing entries.
            auto labeldata = d_labelCellData.getValue();
            labeldata.resize(d_label.getValue().size(), 0.0);
            d_labelCellData.setValue(labeldata);
            std::cerr << "ERROR : label and labelCellData must have the same size... otherwise 0.0 will be apply for all layers"<<std::endl;;
        }
        if(d_labelCellData.getValue().size() > tetraDomain.size() + 1 )
        for (unsigned int i = 0 ; i < tetraDomain.size(); i++)
        {
            data.push_back(d_labelCellData.getValue()[tetraDomain[i]-1]);
        }

        std::cout << "Generated mesh: " << nbp << " points, " << nbe << " tetrahedra."<<std::endl;;

        d_frozen.setValue(true);

        d_newX0.endEdit();
        d_tetrahedra.endEdit();
        d_tetraDomain.endEdit();
    }

    //
    //void MeshGenerationFromImage::draw(const sofa::core::visual::VisualParams* vparams)
    //{
    //    if (d_drawTetras.getValue())
    //    {
    //        helper::ReadAccessor< Data<VecCoord> > x = d_newX0;
    //        helper::ReadAccessor< Data<SeqTetrahedra> > tetrahedra = d_tetrahedra;
    //        helper::ReadAccessor< Data< vector<int> > > tetraDomain = d_tetraDomain;
    //
    //        vparams->drawTool()->setLightingEnabled(false);
    //        std::vector< std::vector<type::Vector3> > pointsDomains[4];
    //        for(unsigned int i=0; i<4; ++i)
    //            pointsDomains[i].resize(m_tetraDomainLabels.size());
    //        int domainLabel = 0;
    //        for(unsigned int i=0; i<tetrahedra.size(); ++i)
    //        {
    //            domainLabel =  std::find(m_tetraDomainLabels.begin(), m_tetraDomainLabels.end(),tetraDomain[i]) - m_tetraDomainLabels.begin();
    //
    //            int a = tetrahedra[i][0];
    //            int b = tetrahedra[i][1];
    //            int c = tetrahedra[i][2];
    //            int d = tetrahedra[i][3];
    //            Coord center = (x[a]+x[b]+x[c]+x[d])*0.125;
    //            Coord pa = (x[a]+center)*Real(0.666667);
    //            Coord pb = (x[b]+center)*Real(0.666667);
    //            Coord pc = (x[c]+center)*Real(0.666667);
    //            Coord pd = (x[d]+center)*Real(0.666667);
    //
    //            pointsDomains[0][domainLabel].push_back(pa);
    //            pointsDomains[0][domainLabel].push_back(pb);
    //            pointsDomains[0][domainLabel].push_back(pc);
    //
    //            pointsDomains[1][domainLabel].push_back(pb);
    //            pointsDomains[1][domainLabel].push_back(pc);
    //            pointsDomains[1][domainLabel].push_back(pd);
    //
    //            pointsDomains[2][domainLabel].push_back(pc);
    //            pointsDomains[2][domainLabel].push_back(pd);
    //            pointsDomains[2][domainLabel].push_back(pa);
    //
    //            pointsDomains[3][domainLabel].push_back(pd);
    //            pointsDomains[3][domainLabel].push_back(pa);
    //            pointsDomains[3][domainLabel].push_back(pb);
    //        }
    //
    //        for(size_t i=0; i<m_tetraDomainLabels.size(); i++)
    //        {
    //            vparams->drawTool()->drawTriangles(pointsDomains[0][i], sofa::type::RGBAColor(fmod(i*0.5,1.5), fmod(0.5-fmod(i*0.5,1.5),1.5)-0.1, 1.0-fmod(i*0.5,1.5), 1));
    //            vparams->drawTool()->drawTriangles(pointsDomains[1][i], sofa::type::RGBAColor(fmod(i*0.5,1.5)-0.1, fmod(0.5-fmod(i*0.5,1.5),1.5)-0.2, 1.0-fmod(i*0.5,1.5), 1));
    //            vparams->drawTool()->drawTriangles(pointsDomains[2][i], sofa::type::RGBAColor(fmod(i*0.5,1.5)-0.2, fmod(0.5-fmod(i*0.5,1.5),1.5)-0.3, 1.0-fmod(i*0.5,1.5), 1));
    //            vparams->drawTool()->drawTriangles(pointsDomains[3][i], sofa::type::RGBAColor(fmod(i*0.5,1.5)-0.3, fmod(0.5-fmod(i*0.5,1.5),1.5), 1.0-fmod(i*0.5,1.5), 1));
    //        }
    //    }
    //}
};

} //cgal

#undef ASSIST_CGAL_HAS_LABELED_MESH_DOMAIN
